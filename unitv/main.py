# Untitled - By: fujio - 月 10 19 2026

import sensor, image, time
import KPU as kpu
from machine import UART
from fpioa_manager import fm
import gc, sys, math, os


# ==================== Cognitive Target の読み取り ====================
# 値（5リングの合計）を読む。モードBから ct_decide(sensor.snapshot, last_rect) で呼ぶ。
# (last_rect は mode A で found を出したときの bbox (x, y, w, h))
#
# 戻り値は「ロボットが投下するレスキューキット数」と同じ:
#     合計 0 (Unharmed) -> 0,  合計 1 (Stable) -> 1,  合計 2 (Harmed) -> 2
#     合計が 0/1/2 以外 / 読み取り失敗 -> -1   (victimではない: 識別してはいけない)
#
# 方針（YOLOのbboxには頼らない）
#   1. 開始点から外向きにレイを飛ばして外周を検出 -> 円フィットで中心と半径Rを求める
#      開始点: x = bboxの中心, y = 画像の中央（yはロボットを動かして合わせる前提）。bboxのw,hやyは使わない
#   2. リング k(0..4) の中央 r = (0.2k + 0.1) * R を全周サンプリング
#   3. 壁(白)で正規化した色を 黒/赤/黄/緑/青 に分類 -> リングごとに多数決
#   4. 5リングの値を合計。隣り合う同色リングも統合せず、5層それぞれを数える
#   5. 複数フレームで投票

CT_DEBUG = True

# ---------------- チューニング用パラメータ ----------------
N_RAYS = 16          # 外周検出のレイ本数
WALL_RUN = 4         # 壁の画素がこの px 数連続したら外周とみなす
SAT_FG = 0.28        # 壁で正規化した彩度がこれ以上 -> 色つき（=ターゲット）
V_FG_LO = 0.40       # 壁に対する明るさ比がこれ未満 -> 黒（=ターゲット）
FIT_RMS = 0.10       # 円フィット残差(RMS) / R の上限
R_MIN = 12           # 許容する外半径[px]
R_MAX = 105
N_ANG = 12           # 各リングで何方向サンプルするか
AGREE = 0.6          # リング内で同じ色が占める割合の下限
V_BLACK = 0.38       # 壁に対する明るさ比がこれ未満 -> 黒
S_COLOR = 0.28       # 彩度がこれ未満（かつ黒でない）-> 判定不能
# 色相の境界[deg]: 赤 | 黄 | 緑 | 青 | 赤
H_RY, H_YG, H_GB, H_BR = 28.0, 80.0, 170.0, 290.0

VAL = {'k': -2, 'r': -1, 'y': 0, 'g': 1, 'b': 2}

_DIRS = [(math.cos(2 * math.pi * i / N_RAYS), math.sin(2 * math.pi * i / N_RAYS))
         for i in range(N_RAYS)]


def _ct_log(*a):
    if CT_DEBUG:
        print("[ct]", *a)


# ---------------- 画素アクセス ----------------
# ctx = (img, W, H, inv)  inv は壁色の逆数 (白で正規化するため)

def _wall_ref(img, W, H):
    # 画面を8x8でサンプルし、明るい上位1/4の平均を「壁の色」とする
    pts = []
    for iy in range(8):
        for ix in range(8):
            p = img.get_pixel(int((ix + 0.5) * W / 8), int((iy + 0.5) * H / 8))
            pts.append((p[0] + p[1] + p[2], p[0], p[1], p[2]))
    pts.sort()
    top = pts[-16:]
    n = len(top)
    r = sum(t[1] for t in top) / n
    g = sum(t[2] for t in top) / n
    b = sum(t[3] for t in top) / n
    return max(r, 1.0), max(g, 1.0), max(b, 1.0)


def _get1(ctx, x, y):
    img, W, H, inv = ctx
    if x < 0 or y < 0 or x >= W or y >= H:
        return None
    p = img.get_pixel(x, y)
    return (min(p[0] * inv[0], 1.3), min(p[1] * inv[1], 1.3), min(p[2] * inv[2], 1.3))


def _get5(ctx, x, y):
    # 十字5点平均
    img, W, H, inv = ctx
    if x < 1 or y < 1 or x >= W - 1 or y >= H - 1:
        return None
    r = g = b = 0
    for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
        p = img.get_pixel(x + dx, y + dy)
        r += p[0]
        g += p[1]
        b += p[2]
    return (min(r * inv[0] / 5, 1.3), min(g * inv[1] / 5, 1.3), min(b * inv[2] / 5, 1.3))


# ---------------- 色分類 ----------------

def _is_fg(c):
    # 壁(白)以外 = ターゲットの画素
    v = max(c)
    if v < V_FG_LO:
        return True
    return (v - min(c)) / v > SAT_FG


def _classify(c):
    r, g, b = c
    v = max(r, g, b)
    if v < V_BLACK:
        return 'k'
    d = v - min(r, g, b)
    if d / v < S_COLOR:
        return None
    if v == r:
        h = 60.0 * (((g - b) / d) % 6.0)
    elif v == g:
        h = 60.0 * ((b - r) / d + 2.0)
    else:
        h = 60.0 * ((r - g) / d + 4.0)
    if h < H_RY or h >= H_BR:
        return 'r'
    if h < H_YG:
        return 'y'
    if h < H_GB:
        return 'g'
    return 'b'


# ---------------- 円フィット ----------------

def _det3(a, b, c, d, e, f, g, h, i):
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)


def _fit(pts):
    # 代数的円フィット (Kasa法): x^2+y^2 = A x + B y + C
    n = len(pts)
    sx = sy = sxx = syy = sxy = sz = szx = szy = 0.0
    for x, y in pts:
        z = x * x + y * y
        sx += x
        sy += y
        sxx += x * x
        syy += y * y
        sxy += x * y
        sz += z
        szx += z * x
        szy += z * y
    D = _det3(sxx, sxy, sx, sxy, syy, sy, sx, sy, n)
    if abs(D) < 1e-6:
        return None
    A = _det3(szx, sxy, sx, szy, syy, sy, sz, sy, n) / D
    B = _det3(sxx, szx, sx, sxy, szy, sy, sx, sz, n) / D
    C = _det3(sxx, sxy, szx, sxy, syy, szy, sx, sy, sz) / D
    cx = A / 2
    cy = B / 2
    r2 = C + cx * cx + cy * cy
    if r2 <= 0:
        return None
    return cx, cy, math.sqrt(r2)


def _residuals(pts, cx, cy, R):
    return [abs(math.sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy)) - R) for x, y in pts]


def _fit_robust(pts):
    # 外れ点（壁のシミ・影など）を落としながら2回フィット。戻り値: (cx, cy, R, rms)
    f = _fit(pts)
    if f is None:
        return None
    for _ in range(2):
        res = _residuals(pts, f[0], f[1], f[2])
        med = sorted(res)[len(res) // 2]
        thr = max(1.5, 2.5 * med)
        keep = [p for p, e in zip(pts, res) if e <= thr]
        if len(keep) < 6 or len(keep) == len(pts):
            break
        f2 = _fit(keep)
        if f2 is None:
            break
        pts = keep
        f = f2
    res = _residuals(pts, f[0], f[1], f[2])
    rms = math.sqrt(sum(e * e for e in res) / len(res))
    return f[0], f[1], f[2], rms


# ---------------- 外周検出 ----------------

def _find_start(ctx, cx0, cy0):
    # 色つき画素（=ターゲット内部）をひとつ見つける。まず中心、次に周囲を探す
    for rad in (0, 5, 10, 15):
        n = 1 if rad == 0 else 8
        for i in range(n):
            a = 2 * math.pi * i / n
            x = int(cx0 + rad * math.cos(a) + 0.5)
            y = int(cy0 + rad * math.sin(a) + 0.5)
            c = _get1(ctx, x, y)
            if c is not None and _is_fg(c):
                return x, y
    return None


def _ray(ctx, sx, sy, dx, dy, rmax):
    # 開始点から外向きに進み、壁がWALL_RUN画素続いたら「最後に色つきだった半径」を返す
    last = 0
    run = 0
    for r in range(1, rmax + 1):
        c = _get1(ctx, int(sx + dx * r + 0.5), int(sy + dy * r + 0.5))
        if c is None:
            return None            # 画像端に到達 -> 不明
        if _is_fg(c):
            last = r
            run = 0
        else:
            run += 1
            if run >= WALL_RUN:
                return last if last >= 3 else None
    return None


# ---------------- リング読み取り ----------------

def _read_rings(ctx, cx, cy, R):
    cols = []
    for k in range(5):                      # k=0: 中心の円, k=4: 一番外のリング
        r = (0.2 * k + 0.1) * R
        cnt = {}
        n = 0
        for i in range(N_ANG):
            a = 2 * math.pi * i / N_ANG
            c = _get5(ctx, int(cx + r * math.cos(a) + 0.5), int(cy + r * math.sin(a) + 0.5))
            if c is None:
                continue
            n += 1
            cl = _classify(c)
            if cl is not None:
                cnt[cl] = cnt.get(cl, 0) + 1
        best = None
        bn = 0
        for key in cnt:
            if cnt[key] > bn:
                best = key
                bn = cnt[key]
        if n == 0 or best is None or bn < AGREE * n:
            _ct_log("ring", k, "unsure", cnt, "of", n)
            return None
        cols.append(best)
    return cols


# ---------------- 公開API ----------------

def ct_read_once(img, hint=None):
    """1フレームから値(0/1/2)を返す。読めない/victimでない場合は None。
    hint=(x, y, w, h) はYOLOのbbox。外周検出の開始点は
        x = bboxの中心 (x+w/2) ... xは動かせないのでbboxから取る
        y = 画像の中央 (H/2)   ... ロボットを動かして合わせてある前提なのでbboxのyは使わない
    hintがNoneのときはxも画像中央を使う。bboxの大きさ(w,h)は使わない。"""
    W = img.width()
    H = img.height()
    ref = _wall_ref(img, W, H)
    ctx = (img, W, H, (1.0 / ref[0], 1.0 / ref[1], 1.0 / ref[2]))

    cy0 = H / 2
    if hint:
        cx0 = hint[0] + hint[2] / 2
    else:
        cx0 = W / 2
    rmax = min(W, H) // 2 - 2

    st = _find_start(ctx, cx0, cy0)
    if st is None:
        _ct_log("NG: no colored area near center")
        return None
    sx, sy = st

    pts = []
    for dx, dy in _DIRS:
        r = _ray(ctx, sx, sy, dx, dy, rmax)
        if r:
            pts.append((dx * r, dy * r))
    if len(pts) < 8:
        _ct_log("NG: too few edge points", len(pts))
        return None

    fit = _fit_robust(pts)
    if fit is None:
        _ct_log("NG: circle fit failed")
        return None
    cx = sx + fit[0]
    cy = sy + fit[1]
    R = fit[2]
    rms = fit[3]
    if CT_DEBUG:
        img.draw_circle(int(cx), int(cy), int(R))
    if R < R_MIN or R > R_MAX or rms > FIT_RMS * R:
        _ct_log("NG: not circle-like R=%d rms=%.1f" % (int(R), rms))
        return None

    cols = _read_rings(ctx, cx, cy, R)
    if cols is None:
        return None
    s = sum(VAL[c] for c in cols)
    _ct_log("rings(center->out)", "".join(cols), "sum", s,
         "R", int(R), "ctr", int(cx), int(cy), "rms %.1f" % rms)
    if s in (0, 1, 2):
        return s
    return None          # 合計が0/1/2以外: 健康状態を表さないターゲット -> victimではない


def ct_decide(snap, hint=None, n_frames=5, min_agree=1):
    """snap: 画像を返す関数 (sensor.snapshot)。hint: found時のbbox (x, y, w, h)。
    開始点は x=bbox中心, y=画像中央。最大n_frames枚読み、min_agree枚以上一致した値(0/1/2)を返す。
    既定(min_agree=1)では、1フレームでも読み取れたらその値を返す。
    読み取れなければ -1。"""
    votes = [0, 0, 0]
    for i in range(n_frames):
        v = ct_read_once(snap(), hint)
        gc.collect()
        if v is not None:
            votes[v] += 1
            if votes[v] >= min_agree:
                return v
        if max(votes) + (n_frames - 1 - i) < min_agree:
            break
    _ct_log("decide: no consensus", votes)
    return -1
# ==================== Cognitive Target の読み取り ここまで ====================


sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_windowing((224, 224))
sensor.skip_frames(time = 2000) # 起動直後の不安定な状態をスキップ


fm.register(34, fm.fpioa.UART1_RX, force=True)
fm.register(35, fm.fpioa.UART1_TX, force=True)
uart = UART(
    UART.UART1,
    115200,
    8,
    0,
    1,
    timeout=1000,
    read_buf_len=4096
)

buffer = b""

# Teensyへの状態行。"S " で始まる行はTeensy側でprintされ、通常の応答とは区別される。
STATUS_INTERVAL_MS = 1000
last_status_ms = time.ticks_ms()
status_frames = 0
last_det = "-"      # モードAで最後に検出したもの（ラベル:スコア）
last_reply = "-"    # モードBで最後にTeensyへ返した値
error_count = 0


def send_status(text):
    try:
        uart.write("S " + text + "\n")
    except Exception as e:
        print("status send error:", e)


model_1_path = "/sd/model1.kmodel"
model_2_path = "/sd/model2.kmodel"



input_size = (224, 224)


labels_1 = ['ct', 'letter']
anchors_1 = [3.09, 3.06, 2.81, 2.66, 2.38, 2.31, 2.59, 1.69, 2.59, 0.97]

# Unharmed: 2 (deploy 0)
# Stable: 3 (deploy 1)
# Harmed: 1 (deploy 2)
labels_2 = ['3', '1', '2']
anchors_2 = [2.19, 1.59, 1.36, 0.78, 3.91, 3.41, 2.62, 2.5, 1.19, 1.22]


task = None
loaded_model = 0    # 今読み込まれているモデル（0: なし）


def switch_model(num):
    # 指定のモデルを読み込む。すでに読み込まれていれば何もしない（読み込みには約1.7秒かかる）。
    # 失敗したら例外を出す。その場合 loaded_model は 0 になり、次に呼ばれたとき読み込み直す。
    global task, loaded_model
    if loaded_model == num:
        return
    if task is not None:
        old = task
        task = None
        loaded_model = 0
        kpu.deinit(old)
        old = None
    for attempt in range(2):
        gc.collect()    # 空きメモリが少ないまま読み込むと失敗することがある
        try:
            if num == 1:
                new_task = kpu.load(model_1_path)
                kpu.init_yolo2(new_task, 0.5, 0.3, 5, anchors_1)
            else:
                new_task = kpu.load(model_2_path)
                kpu.init_yolo2(new_task, 0.5, 0.3, 5, anchors_2)
            task = new_task
            loaded_model = num
            return
        except Exception as e:
            send_status("error: model%d load failed: %s" % (num, error_text(e)))
            send_status("model%d file: %s heap=%s mem=%d" % (
                num, file_info(model_1_path if num == 1 else model_2_path), heap_free(), gc.mem_free()))
            if attempt == 1:
                raise


def error_text(e):
    # メッセージが空・文字化けの例外でも種類が分かるようにする
    text = "".join([c for c in str(e) if " " <= c <= "~"])
    return (type(e).__name__ + ": " + text)[:80]


def file_info(path):
    # モデルファイルの大きさと先頭4バイト（なければ NG）
    try:
        size = os.stat(path)[6]
        f = open(path, "rb")
        head = f.read(4)
        f.close()
        return "%d bytes head=%s" % (size, "".join(["%02x" % b for b in head]))
    except Exception as e:
        return "NG " + error_text(e)


def heap_free():
    # モデルの読み込みに使うシステムヒープの空き（gc.mem_free()とは別）
    try:
        from Maix import utils
        return str(utils.heap_free())
    except Exception:
        return "?"


def reply(value):
    # モードBの返答。1回だけ返し、Teensyから mode c が来るまで待つ
    global last_reply, now_mode
    last_reply = value
    now_mode = "REPLIED"
    uart.write(value + "\n")


frame_count = 0
now_mode = "A"

last_found = None
last_rect = None  

# 起動直後にモデル2が読み込めるか確認しておく（結果は状態行の m2= にも出す）
send_status("model1 file: " + file_info(model_1_path) + " heap=" + heap_free())
send_status("model2 file: " + file_info(model_2_path))
model2_boot = "NG"
try:
    switch_model(2)
    model2_boot = "ok"
except Exception as e:
    print("Error:", e)
send_status("boot model2 " + model2_boot + " heap=" + heap_free())

try:
    switch_model(1)
    send_status("boot ok (model1 loaded)")
except Exception as e:
    print("Error:", e)  # モードAの中で読み込み直す
last_error_ms = time.ticks_ms()


while True:
    try:
        data = uart.read()
        if data: # 受信チェック
            buffer += data
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                # CRLF（\r\n）にも対応
                line = line.strip()
                if line:
                    text = line.decode("utf-8")
                    if text == "mode a":
                        now_mode = "A"
                        switch_model(1)     # すでにモデル1なら何もしない
                        print("mode a")
                        send_status("mode a (model1)")
                    elif text == "mode b":
                        now_mode = "B"
                        # Cognitive Targetはモデルを使わずに読むので切り替えない
                        if last_found == "letter":
                            switch_model(2)
                        print("mode b")
                        send_status("mode b (model%d, %s)" % (loaded_model, last_found))
                    elif text == "mode c":
                        now_mode = "C"
                        print("mode c")
                        send_status("mode c")



        if now_mode == "A": # モードA
            switch_model(1)     # 前回の読み込みに失敗していたら読み込み直す
            img = sensor.snapshot()
            if frame_count % 2 == 0:
                objects = kpu.run_yolo2(task, img)

                if objects:
                    for obj in objects:
                        img.draw_rectangle(obj.rect())
                        label_text = labels_1[obj.classid()]
                        score = round(obj.value(), 2)

                        # ログのテキスト作成（例: "m, 0.68"）
                        log_line = str(label_text) + ", " + str(score)
                        print(log_line)
                        last_det = "%s:%.2f" % (label_text, score)

                        x, y, w, h = obj.rect()
                        cx = x + w / 2
                        cy = y + h / 2

                        if 100 < cy and cy < 124:
                            uart.write("found\n")
                            send_status("found %s score=%.2f cy=%d" % (label_text, score, int(cy)))
                            last_found, last_rect = label_text, (x, y, w, h) 
                            # Teensy から mode b が返るまで同じ検出を通知しない。
                            now_mode = "WAIT_B"
                            break
                #frame_count += 1
        elif now_mode == "WAIT_B":
            # found を一度送った後の応答待ち。UART 受信処理で mode b に遷移する。
            pass
        elif now_mode == "B":
            if last_found == "letter": #文字でモードBに入ったとき
                # 最大3フレーム撮影し、1フレームでも検出できたらその結果で判定する。
                result = None
                for i in range(3):
                    img = sensor.snapshot()
                    objects = kpu.run_yolo2(task, img)
                    frame_score = 0
                    if objects:
                        for obj in objects:
                            img.draw_rectangle(obj.rect())
                            label_text = labels_2[obj.classid()]
                            score = round(obj.value(), 2)

                            # ログのテキスト作成（例: "m, 0.68"）
                            log_line = str(label_text) + ", " + str(score)
                            print(log_line)

                            # フレーム内で最も信頼度が高い候補だけを採用する。
                            if score > 0.7 and score > frame_score:
                                result = label_text
                                frame_score = score
                    if result is not None:
                        break

                if result == "2":
                    reply("0")   #投下数0
                elif result == "3":
                    reply("1")
                elif result == "1":
                    reply("2")
                else:
                    reply("-1")  #被災者違ったわ
                send_status("letter %s -> reply %s" % (result, last_reply))
            else: #Cognitive TargetでモードBに入った時
                reply(str(ct_decide(sensor.snapshot, last_rect)))
                send_status("ct -> reply %s" % last_reply)

        elif now_mode == "C" or now_mode == "REPLIED":
            pass



        frame_count += 1

        # 1秒ごとに状態をTeensyへ送る
        status_frames += 1
        now_ms = time.ticks_ms()
        elapsed = time.ticks_diff(now_ms, last_status_ms)
        if elapsed >= STATUS_INTERVAL_MS:
            fps = status_frames * 1000.0 / elapsed
            send_status("mode=%s fps=%.1f det=%s reply=%s err=%d mem=%d heap=%s m2=%s" % (
                now_mode, fps, last_det, last_reply, error_count, gc.mem_free(), heap_free(), model2_boot))
            last_status_ms = now_ms
            status_frames = 0
            gc.collect()    # 空きが無くなる前にこまめに片付ける

    except Exception as e:
        print("Error:", e)
        error_count += 1
        now_ms = time.ticks_ms()
        # 同じエラーが続いてもログが埋まらないよう0.5秒に1回まで送る
        if error_count == 1 or time.ticks_diff(now_ms, last_error_ms) >= 500:
            last_error_ms = now_ms
            send_status("error: mode=%s %s" % (now_mode, error_text(e)))
        if now_mode == "B":
            # 判定できなかった。Teensyを待たせ続けないよう「被災者ではない」と返す
            reply("-1")
            send_status("mode b failed -> reply -1")
