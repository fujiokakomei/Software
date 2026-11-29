// RCJ rescue maze 2026
#include <Arduino.h>
#include <array>
#include <vector>

#include "Buttons.hpp"
#include "Control.hpp"
#include "LoadCell.hpp"
#include "Mapping.hpp"
#include "Motor.hpp"
#include "RescueKits.hpp"
#include "Sensors.hpp"
#include "upperVL53.hpp"
#include "UnitV.hpp"
#include "Walls.hpp"
#include "SearchApp.hpp"
#include "Debug.hpp"



rcj_maze::MazeMapper mazeMapper;
rcj_maze::RobotPose robotPose;
rcj_maze::RobotPose lastCheckpointPose;


int startButtonPin = 37;
int spare1ButtonPin = 36;
int spare2ButtonPin = 33;
buttons::ButtonManager startButton; // スタート、走行中のLoP時に一時停止、リスタート
buttons::ButtonManager spare1Button; // 予備1
buttons::ButtonManager spare2Button; // 予備2


int rightLoadCellPin = 24;
int leftLoadCellPin = 25;
loadcells::LoadCellManager loadCellManager;


int m1_1 = 0;
int m1_2 = 1; //    M4------M1
int m2_1 = 2; //    |       |
int m2_2 = 3; //    |       |
int m3_1 = 4; //    |       |
int m3_2 = 5; //    M3------M2
int m4_1 = 6;
int m4_2 = 7;
tb67::ControlMotors controlMotors;


int rightKitPin = 22;
int leftKitPin = 23;
// 投下機構のサーボ角度（普段 → 投下時に動かして少し待ち、普段に戻す）
int rightKitIdleAngle = 135;
int rightKitDeployAngle = 180;
int leftKitIdleAngle = 45;
int leftKitDeployAngle = 0;
int ledPin = 32;
int rescueKitQuantity = 4;
rescuekits::RescueKitManager rightKit;
rescuekits::RescueKitManager leftKit;


int ledPinTCS = 40;
int vl53StatusLedPin = 29; // 上部VL53が全て正常なとき点灯
sensors::SensorManager sensorManager;


uppervl53s::UpperVL53s upperVL53s(Serial8);


walls::Walls checkWalls(upperVL53s);


unitv::UnitVLink rightCam(Serial3, "right"); // UnitV 1
unitv::UnitVLink leftCam(Serial5, "left");   // UnitV 2


controlrobot::ControlRobot controlRobot(
    rightCam, leftCam, // UnitV x2
    controlMotors, 
    sensorManager, 
    rightKit, leftKit, // RescueKit x2
    loadCellManager, 
    upperVL53s
);


// 後から探索アルゴリズム変えやすい(?)ように一応インスタンス化したものを使う
searchapp::searchApp _searchApp;


//===========================================================================================================================


bool isFirstBoot = true; // 探索開始時にfalseにする

enum class RobotState
{
    WaitingStart, // 電源入れたとき
    Searching, // 探索中
    Paused, // LoPにより一時停止中
    Returning, // 探索終了したので帰還中
    Finished // 終わった
};

RobotState robotState;
RobotState resumeStateAfterPause = RobotState::Searching;

searchapp::SearchResult searchResult;

std::array<bool, 4> nowWall;

int moveResult;

int defaultSpeed = 160; // デフォルト前進速度

std::vector<searchapp::SearchMove> returnWay; // 帰り道
rcj_maze::FloorPath returnCoordinate; // 帰り道座標


//===========================================================================================================================

// ---- デバッグ表示用 ----
const char* stateName(RobotState state)
{
    switch (state)
    {
    case RobotState::WaitingStart: return "WaitingStart";
    case RobotState::Searching: return "Searching";
    case RobotState::Paused: return "Paused";
    case RobotState::Returning: return "Returning";
    case RobotState::Finished: return "Finished";
    }
    return "?";
}

const char* dirName(rcj_maze::Direction dir)
{
    switch (dir)
    {
    case rcj_maze::NORTH: return "N";
    case rcj_maze::EAST: return "E";
    case rcj_maze::SOUTH: return "S";
    case rcj_maze::WEST: return "W";
    }
    return "?";
}

const char* moveName(searchapp::SearchMove move)
{
    switch (move)
    {
    case searchapp::SearchMove::Forward: return "Forward";
    case searchapp::SearchMove::Right: return "Right";
    case searchapp::SearchMove::Back: return "Back";
    case searchapp::SearchMove::Left: return "Left";
    case searchapp::SearchMove::Finished: return "Finished";
    }
    return "?";
}

const char* moveResultName(int result)
{
    switch (result)
    {
    case -1: return "timeout/error";
    case 0: return "ok";
    case 1: return "checkpoint";
    case 2: return "blue";
    case 3: return "red";
    case 4: return "black";
    case controlrobot::ControlRobot::kMoveResultObstacleNextTile: return "obstacle->next tile";
    case controlrobot::ControlRobot::kMoveResultObstacleSecondNextTile: return "obstacle->2nd next tile";
    case controlrobot::ControlRobot::kMoveResultSlope: return "slope";
    }
    return "?";
}

void printPose(const char* label)
{
    DBG("%s pose floor=%d (%d,%d) dir=%s", label,
        robotPose.floor, robotPose.x, robotPose.y, dirName(robotPose.dir));
}

// 壁の有無と、判定に使った上部VL53 (0:前 3:右 6:後 9:左) の値[mm]
void printWalls(const char* label, const std::array<bool, 4>& walls)
{
    const uint16_t* d = upperVL53s.distance_data; // readWall() で最後に受信した値
    DBG("%s walls F=%d R=%d B=%d L=%d  vl53 0=%u 3=%u 6=%u 9=%u", label,
        walls[0], walls[1], walls[2], walls[3], d[0], d[3], d[6], d[9]);
}

// ステート変化をloop()の先頭で表示する
void printStateChange()
{
    static bool first = true;
    static RobotState lastState = RobotState::WaitingStart;
    if (first || lastState != robotState)
    {
        DBG("STATE %s -> %s", first ? "-" : stateName(lastState), stateName(robotState));
        first = false;
        lastState = robotState;
    }
}

rcj_maze::Direction directionFromDelta(int dx, int dy)
{
    if (dx > 0) return rcj_maze::EAST;
    if (dx < 0) return rcj_maze::WEST;
    if (dy < 0) return rcj_maze::SOUTH;
    return rcj_maze::NORTH;
}

bool stopIfStartButtonInterrupted(tb67::ControlMotors& motors)
{
    if (!buttons::consumeStartButtonInterrupt())
    {
        return false;
    }

    motors.stopRobot();
    return true;
}

bool waitWithStartButton(tb67::ControlMotors& motors, unsigned long durationMs)
{
    const unsigned long startTime = millis();
    while (millis() - startTime < durationMs)
    {
        if (stopIfStartButtonInterrupted(motors))
        {
            return true;
        }
    }
    return false;
}

void pauseForLoP(RobotState resumeState)
{
    DBG("PAUSE (LoP / 中断) resume=%s", stateName(resumeState));
    printPose("PAUSE");
    controlMotors.stopRobot();
    resumeStateAfterPause = resumeState;
    robotState = RobotState::Paused;
}

bool pauseIfStartButtonConsumedDuring(RobotState resumeState)
{
    if (!buttons::takeConsumedStartButtonInterrupt())
    {
        return false;
    }

    pauseForLoP(resumeState);
    return true;
}

bool pauseAfterMotionIfInterrupted(bool completed, RobotState resumeState)
{
    if (pauseIfStartButtonConsumedDuring(resumeState))
    {
        return true;
    }

    if (!completed)
    {
        pauseForLoP(resumeState);
        return true;
    }

    return false;
}

bool turnOrPause(float degrees, RobotState resumeState)
{
    return pauseAfterMotionIfInterrupted(controlRobot.turnDegrees(degrees), resumeState);
}

bool turnToDirectionOrPause(rcj_maze::Direction targetDirection, RobotState resumeState)
{
    const int relative = (static_cast<int>(targetDirection) - static_cast<int>(robotPose.dir) + 4) % 4;
    float degrees = 0.0f;

    switch (relative)
    {
    case 1:
        degrees = 90.0f;
        break;
    case 2:
        degrees = 180.0f;
        break;
    case 3:
        degrees = -90.0f;
        break;
    default:
        break;
    }

    if (degrees != 0.0f && turnOrPause(degrees, resumeState))
    {
        return true;
    }

    robotPose.dir = targetDirection;
    return false;
}

// 坂を通過し終えた後の座標・地図の更新。
// robotPose は坂の手前（または上端）のセル、robotPose.dir は坂の方向のまま呼ぶ。
void updatePoseAfterSlope(bool updateMapAfterTraversal)
{
    const int startFloor = robotPose.floor;

    DBG("SLOPE passed: direction=%s (ジャイロ判定)",
        controlRobot.lastSlopeDirection() > 0 ? "up" : (controlRobot.lastSlopeDirection() < 0 ? "down" : "unknown"));

    // 坂セルを経由して反対側フロアの通常セルへ移動する。
    mazeMapper.moveForward(robotPose.x, robotPose.y, robotPose.dir);
    if (updateMapAfterTraversal)
    {
        nowWall = {false, true, false, true};
        mazeMapper.updateMap(robotPose.floor, robotPose.x, robotPose.y, robotPose.dir, nowWall);
    }

    mazeMapper.moveForward(robotPose.x, robotPose.y, robotPose.dir);
    robotPose.floor = startFloor == 0 ? 1 : 0;

    if (updateMapAfterTraversal)
    {
        checkWalls.readWall(nowWall);
        printWalls("after slope", nowWall);
        mazeMapper.updateMap(robotPose.floor, robotPose.x, robotPose.y, robotPose.dir, nowWall);
    }
    printPose("after slope");
}

// 地図上で分かっている坂を、手前（または上端）から通過した先の通常セルまで移動する。
// 呼び出し前に robotPose.dir を、通る坂の方向へ合わせておく。
bool traverseSlope(RobotState resumeState, bool updateMapAfterTraversal)
{
    if (robotPose.floor < 0 || robotPose.floor >= rcj_maze::MazeMapper::kFloorCount)
    {
        pauseForLoP(resumeState);
        return false;
    }

    printPose("traverse known slope from");
    // 上り・下りはジャイロの傾きで判断する
    const bool completed = controlRobot.traverseSlope(defaultSpeed, sensorManager.readYaw());
    if (pauseAfterMotionIfInterrupted(completed, resumeState))
    {
        return false;
    }

    updatePoseAfterSlope(updateMapAfterTraversal);
    return true;
}

// 前進中にジャイロで坂を検出し、すでに坂を通過し終えたときの処理。
// 地図上の階は 0 と 1 の2つなので、今いる階から見て反対側の階へつながる坂として登録する。
void registerDetectedSlope()
{
    printPose("register new slope from");
    if (robotPose.floor == 0)
    {
        mazeMapper.markRampUp(robotPose.floor, robotPose.x, robotPose.y, robotPose.dir);
    }
    else
    {
        mazeMapper.markRampDown(robotPose.floor, robotPose.x, robotPose.y, robotPose.dir);
    }
    updatePoseAfterSlope(true);
}

bool moveForward()
{
    const rcj_maze::FloorPosition startPosition(
        robotPose.floor, robotPose.x, robotPose.y);
    const rcj_maze::FloorPosition goalPosition(
        searchResult.nextFloor, searchResult.nextX, searchResult.nextY);
    DBG("MOVE start (%d,%d,f%d) -> (%d,%d,f%d) dir=%s",
        startPosition.x, startPosition.y, startPosition.floor,
        goalPosition.x, goalPosition.y, goalPosition.floor, dirName(searchResult.absoluteDirection));
    moveResult = controlRobot.moveForwardOneBlock(
        defaultSpeed, sensorManager.readYaw(), startPosition, goalPosition, mazeMapper);
    DBG("MOVE result=%d (%s)", moveResult, moveResultName(moveResult));
    if (moveResult < 0)
    {
        pauseForLoP(robotState);
        return false;
    }
    if (pauseIfStartButtonConsumedDuring(robotState))
    {
        return false;
    }

    switch (moveResult)
    {
    case 0: // 何事もなく成功
        robotPose.floor = searchResult.nextFloor;
        robotPose.x = searchResult.nextX;
        robotPose.y = searchResult.nextY;
        robotPose.dir = searchResult.absoluteDirection;
        break;

    case 1: // チェックポイント＆成功
        robotPose.floor = searchResult.nextFloor;
        robotPose.x = searchResult.nextX;
        robotPose.y = searchResult.nextY;
        robotPose.dir = searchResult.absoluteDirection;
        mazeMapper.markCheckpoint(robotPose.floor, robotPose.x, robotPose.y);

        lastCheckpointPose.x = robotPose.x;
        lastCheckpointPose.y = robotPose.y;
        lastCheckpointPose.floor = robotPose.floor;
        lastCheckpointPose.dir = robotPose.dir; // 実際には使わんけど一応
        break;

    case 2: // 青タイル
        robotPose.floor = searchResult.nextFloor;
        robotPose.x = searchResult.nextX;
        robotPose.y = searchResult.nextY;
        robotPose.dir = searchResult.absoluteDirection;
        mazeMapper.markBlue(robotPose.floor, robotPose.x, robotPose.y);
        controlMotors.brakeRobot(); //完全に停止
        if (waitWithStartButton(controlMotors, 5000)) // 5秒停止
        {
            break;
        }
        break;

    case 3: // 赤タイル
        mazeMapper.markRed(robotPose.floor, searchResult.nextX, searchResult.nextY);
        break;

    case 4: // 黒タイル
        mazeMapper.markBlack(robotPose.floor, searchResult.nextX, searchResult.nextY);
        break;

    case controlrobot::ControlRobot::kMoveResultObstacleNextTile:
        // 回避後も、開始位置から次のタイル中心で停止している。
        robotPose.floor = searchResult.nextFloor;
        robotPose.x = searchResult.nextX;
        robotPose.y = searchResult.nextY;
        robotPose.dir = searchResult.absoluteDirection;
        break;

    case controlrobot::ControlRobot::kMoveResultSlope:
        // 次のタイルが坂だった。坂を抜けた先のタイル中心にいる。
        robotPose.dir = searchResult.absoluteDirection;
        registerDetectedSlope();
        break;

    case controlrobot::ControlRobot::kMoveResultObstacleSecondNextTile:
        // ControlRobot 側で中間タイルの壁情報は記録済み。座標も物理位置に合わせる。
        mazeMapper.moveForward(robotPose.x, robotPose.y, searchResult.absoluteDirection, 2);
        robotPose.floor = searchResult.nextFloor;
        robotPose.dir = searchResult.absoluteDirection;
        break;

    default:
        break;
    }

    if (pauseIfStartButtonConsumedDuring(robotState))
    {
        return false;
    }

    printPose("MOVE end");
    delay(2000);
    return true;
}

bool returnFromLoP()
{
    robotPose.x = lastCheckpointPose.x;
    robotPose.y = lastCheckpointPose.y;
    robotPose.floor = lastCheckpointPose.floor;

    float yaw = sensorManager.readYaw();
    DBG("RESUME from last checkpoint floor=%d (%d,%d) yaw=%.1f",
        robotPose.floor, robotPose.x, robotPose.y, yaw);
    if (315 <= yaw || 45 > yaw)
    {
        if (45 > yaw)
        {
            if (!controlRobot.turnDegrees(-yaw))
            {
                return false;
            }
        }
        else
        {
            if (!controlRobot.turnDegrees(360 - yaw))
            {
                return false;
            }
        }
        robotPose.dir = rcj_maze::NORTH;
    }
    else if (45 <= yaw && 135 > yaw)
    {
        if (!controlRobot.turnDegrees(90 - yaw))
        {
            return false;
        }
        robotPose.dir = rcj_maze::EAST;
    }
    else if (135 <= yaw && 225 > yaw)
    {
        if (!controlRobot.turnDegrees(180 - yaw))
        {
            return false;
        }
        robotPose.dir = rcj_maze::SOUTH;
    }
    else if (225 <= yaw && 315 > yaw)
    {
        if (!controlRobot.turnDegrees(270 - yaw))
        {
            return false;
        }
        robotPose.dir = rcj_maze::WEST;
    }

    return true;
}

//===========================================================================================================================


void setup()
{
    Serial.begin(115200); // デバッグ用USBシリアル
    upperVL53s.begin(115200); // rp2040 (Serial8、受信バッファを増やして開始)
    upperVL53s.setStatusLed(vl53StatusLedPin);
    //delay(5500);
    rightCam.begin(115200); // UnitV 1 (Serial3)
    leftCam.begin(115200);  // UnitV 2 (Serial5)


    startButton.setupButton(startButtonPin);
    spare1Button.setupButton(spare1ButtonPin);
    spare2Button.setupButton(spare2ButtonPin);
    buttons::setupStartButtonInterrupt(startButtonPin);


    loadCellManager.setupLoadCells(rightLoadCellPin, leftLoadCellPin);


    controlMotors.setupMotors(
        m1_1, m1_2, 
        m2_1, m2_2, 
        m3_1, m3_2, 
        m4_1, m4_2
    );


    rightKit.setupRescueKits(rightKitPin, ledPin, rescueKitQuantity, rightKitIdleAngle, rightKitDeployAngle);
    leftKit.setupRescueKits(leftKitPin, ledPin, rescueKitQuantity, leftKitIdleAngle, leftKitDeployAngle);


    robotState = RobotState::WaitingStart;
    DBG("setup done. スタートボタンでセンサー初期化と探索開始");
}


void loop()
{
    printStateChange();

    // UnitVの状態行を受信してprintする（走行中は前進処理の中でも受信する）
    rightCam.poll();
    leftCam.poll();

    // 走っていない間もRP2040からの受信を処理し、状態LED(pin 29)を更新する
    if (robotState == RobotState::WaitingStart ||
        robotState == RobotState::Paused ||
        robotState == RobotState::Finished)
    {
        static uint16_t idleDistances[uppervl53s::UpperVL53s::NUM_SENSORS];
        upperVL53s.getVL53s(idleDistances);
    }

    if (buttons::consumeStartButtonInterrupt())
    {
        DBG("START button pressed (state=%s)", stateName(robotState));
        if (isFirstBoot) // 起動後最初のスタートのみ
        {
            // センサーキャリブレーションなど
            DBG("sensor setup...");
            if (!sensorManager.setupSensors(ledPinTCS))
            {
                DBG("ERROR sensor setup failed. もう一度スタートボタンを押す");
                controlMotors.stopRobot();
                robotState = RobotState::WaitingStart;
                buttons::takeConsumedStartButtonInterrupt();
                return;
            }
            delay(500); // 一応


            // mapper準備
            robotPose.floor = 0;
            robotPose.x = 0;
            robotPose.y = 0;
            robotPose.dir = rcj_maze::NORTH;

            lastCheckpointPose.floor = robotPose.floor;
            lastCheckpointPose.x = robotPose.x;
            lastCheckpointPose.y = robotPose.y;
            lastCheckpointPose.dir = robotPose.dir;

            checkWalls.readWall(nowWall);
            printWalls("start", nowWall);
            mazeMapper.updateMap(robotPose.floor, robotPose.x, robotPose.y, robotPose.dir, nowWall); // (0, 0)を作成

            isFirstBoot = false;
            robotState = RobotState::Searching;
            // センサー初期化中（約2秒）にボタンを触っていても探索を止めない
            buttons::clearStartButtonInterrupt();
        }
        else
        {
            if (robotState == RobotState::Searching)
            {
                pauseForLoP(RobotState::Searching);
            }
            else if (robotState == RobotState::Returning)
            {
                pauseForLoP(RobotState::Returning);
            }
            else if (robotState == RobotState::Paused)
            {
                delay(500); // 一応
                if (returnFromLoP())
                {
                    robotState = resumeStateAfterPause;
                }
                else
                {
                    pauseForLoP(resumeStateAfterPause);
                }
            }

            buttons::takeConsumedStartButtonInterrupt();
        }
    }

    switch (robotState)
    {
    case RobotState::Searching:
        checkWalls.readWall(nowWall);

        // 次行くとこ決める、今の壁情報はここでupdateMap()される
        // 坂は事前に距離センサーで推定せず、前進中にジャイロで検出して地図に登録する
        // （moveForwardOneBlock が kMoveResultSlope を返す）。
        printPose("SEARCH");
        printWalls("SEARCH", nowWall);
        searchResult = _searchApp.decideNextMove(mazeMapper, robotPose, nowWall, false);
        DBG("SEARCH decide move=%s next=(%d,%d,f%d) dir=%s slope=%d finished=%d",
            moveName(searchResult.move), searchResult.nextX, searchResult.nextY, searchResult.nextFloor,
            dirName(searchResult.absoluteDirection), searchResult.nextIsSlope, searchResult.finished);
        
        if (!searchResult.finished)
        {
            if (searchResult.nextIsSlope)
            {
                if (turnToDirectionOrPause(searchResult.absoluteDirection, RobotState::Searching))
                {
                    break;
                }
                traverseSlope(RobotState::Searching, true);
            }
            else if (searchResult.move == searchapp::SearchMove::Forward) // 前進時のみ前方が何か見る
            {
                moveForward();
            }
            else if (searchResult.move == searchapp::SearchMove::Right)
            {
                if (turnOrPause(85, RobotState::Searching))
                {
                    break;
                }
                moveForward();
            }
            else if (searchResult.move == searchapp::SearchMove::Left)
            {
                if (turnOrPause(-85, RobotState::Searching))
                {
                    break;
                }
                moveForward();
            }
            else if (searchResult.move == searchapp::SearchMove::Back)
            {
                if (turnOrPause(175, RobotState::Searching))
                {
                    break;
                }
                moveForward();
            }
        }
        else
        {
            robotState = RobotState::Returning;
        }

        break;
    
    case RobotState::Paused: // 一時停止中
        break;

    case RobotState::Returning: // decideNextMoveでFinishedになったら座標(0, 0)に帰る
    {
        returnCoordinate = _searchApp.decideReturnWay(mazeMapper, robotPose, returnWay);
        DBG("RETURN path length=%u", static_cast<unsigned>(returnCoordinate.size()));
        printPose("RETURN");

        if (returnCoordinate.size() < 2)
        {
            // すでに初期位置にいる or 経路なし
            robotState = RobotState::Finished;
            break;
        }

        bool returnInterrupted = false;
        bool returnPathNeedsReplan = false;
        size_t i = 0;
        while (i + 1 < returnCoordinate.size() && !returnInterrupted)
        {
            const rcj_maze::FloorPosition &from = returnCoordinate[i];
            const rcj_maze::FloorPosition &next = returnCoordinate[i + 1];
            DBG("RETURN step %u/%u (%d,%d,f%d) -> (%d,%d,f%d)",
                static_cast<unsigned>(i + 1), static_cast<unsigned>(returnCoordinate.size() - 1),
                from.x, from.y, from.floor, next.x, next.y, next.floor);
            const rcj_maze::Cell *currentCell = mazeMapper.findCell(from.floor, from.x, from.y);
            const rcj_maze::Cell *nextCell = mazeMapper.findCell(next.floor, next.x, next.y);

            const bool startsFloorLink = currentCell != nullptr && currentCell->hasFloorLink &&
                currentCell->linkedFloor == next.floor &&
                currentCell->linkedX == next.x &&
                currentCell->linkedY == next.y;
            const bool entersSlope = nextCell != nullptr && nextCell->slope && nextCell->hasFloorLink &&
                directionFromDelta(next.x - from.x, next.y - from.y) == nextCell->floorLinkDirection;

            if (startsFloorLink || entersSlope)
            {
                // 上端から下る場合は現在セル、手前から上る場合は次の坂セルに
                // 保存された向きを使う。坂の途中では向きは変わらない。
                const rcj_maze::Direction slopeDirection = startsFloorLink
                    ? currentCell->floorLinkDirection
                    : nextCell->floorLinkDirection;
                if (turnToDirectionOrPause(slopeDirection, RobotState::Returning))
                {
                    returnInterrupted = true;
                    break;
                }
                if (!traverseSlope(RobotState::Returning, false))
                {
                    returnInterrupted = true;
                    break;
                }

                // 経路上の「坂セル」と「フロアリンク」を一度の物理移動で通過した。
                // 予定座標と合わなければ、誤った坂へ進み続けないよう停止する。
                if (i + 2 >= returnCoordinate.size() ||
                    robotPose.floor != returnCoordinate[i + 2].floor ||
                    robotPose.x != returnCoordinate[i + 2].x ||
                    robotPose.y != returnCoordinate[i + 2].y)
                {
                    DBG("ERROR RETURN: 坂を通過した後の位置が予定経路と合わない");
                    controlMotors.stopRobot();
                    pauseForLoP(RobotState::Returning);
                    returnInterrupted = true;
                    break;
                }

                i += 2;
                continue;
            }

            // フロアをまたぐ辺は必ず有効なフロアリンクでなければならない。
            if (from.floor != next.floor)
            {
                DBG("ERROR RETURN: フロアリンクでない場所で階が変わる経路");
                controlMotors.stopRobot();
                pauseForLoP(RobotState::Returning);
                returnInterrupted = true;
                break;
            }

            const rcj_maze::Direction targetDirection = directionFromDelta(
                next.x - from.x, next.y - from.y);
            if (turnToDirectionOrPause(targetDirection, RobotState::Returning))
            {
                returnInterrupted = true;
                break;
            }

            // 通常の1マス移動
            searchResult.nextFloor = next.floor;
            searchResult.nextX = next.x;
            searchResult.nextY = next.y;
            searchResult.nextIsSlope = false;
            searchResult.absoluteDirection = targetDirection;
            returnInterrupted = !moveForward();
            if (!returnInterrupted &&
                (moveResult == controlrobot::ControlRobot::kMoveResultObstacleSecondNextTile ||
                 moveResult == controlrobot::ControlRobot::kMoveResultSlope))
            {
                // 予定経路の1マス先まで進んだので、現在位置から帰還経路を作り直す。
                DBG("RETURN replan (%s)", moveResultName(moveResult));
                returnPathNeedsReplan = true;
                break;
            }
            ++i;
        }

        if (returnInterrupted)
        {
            break;
        }
        if (returnPathNeedsReplan)
        {
            break;
        }

        DBG("RETURN reached start tile. finished!");
        // LED点滅
        controlMotors.brakeRobot();

        for (int i = 0; i < 10; i++)
        {
            digitalWrite(ledPin, HIGH);
            delay(1000);
            digitalWrite(ledPin, LOW);
            delay(1000);
        }

        robotState = RobotState::Finished;
        break;
    }

    case RobotState::Finished: // 終わった
        break;

    default:
        break;
    }
}
