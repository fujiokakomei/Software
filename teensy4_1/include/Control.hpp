#pragma once

#include <Arduino.h>

#include "SlopeDetector.hpp"

namespace tb67 {class ControlMotors;}
namespace sensors {class SensorManager;}
namespace rescuekits {class RescueKitManager;}
namespace loadcells {class LoadCellManager;}
namespace uppervl53s {class UpperVL53s;}
namespace unitv {class UnitVLink;}
namespace rcj_maze {class MazeMapper; struct FloorPosition;}

namespace controlrobot // Motor.cppとSensors.cppなどを使って細かい制御するやつ
{
class ControlRobot
{
private:
    tb67::ControlMotors& _motors;
    sensors::SensorManager& _sensors;

    unitv::UnitVLink& _rightCam;
    unitv::UnitVLink& _leftCam;
    //HardwareSerial& _rp2040;

    loadcells::LoadCellManager& _loadCells;

    uppervl53s::UpperVL53s& _vl53s;

    const float DELTA_T = 0.004;
    const float KP = 1.2;
    const float KI = 0.0;
    const float KD = 0.04;

    float _pidIntegral = 0.0f;
    float _pidPrevError = 0.0f;

    uint16_t distance_data[12] = {0};

public:
    rescuekits::RescueKitManager& _rightKits;
    rescuekits::RescueKitManager& _leftKits;

    ControlRobot(unitv::UnitVLink& rightCam, 
        unitv::UnitVLink& leftCam, 
        //HardwareSerial& rp2040,
        tb67::ControlMotors& motors, 
        sensors::SensorManager& sensors,
        rescuekits::RescueKitManager& rightKits,
        rescuekits::RescueKitManager& leftKits,
        loadcells::LoadCellManager& loadcell,
        uppervl53s::UpperVL53s& vl53s
    ) : _motors(motors), 
    _sensors(sensors), 
    _rightCam(rightCam), 
    _leftCam(leftCam), 
    //_rp2040(rp2040),
    _loadCells(loadcell),
    _vl53s(vl53s),
    _rightKits(rightKits), 
    _leftKits(leftKits) {}


    float convertSensorValue(uint16_t distanceMm, int sensorIndex); //斜めとかをsinで90度の時の角度に変換
    int isWall(); // 左右に壁があるか
    float wallFollowingOperation();

    float PID(float target_yaw);
    // タイムアウトまたは通信待ちタイムアウト時は-1を返す。
    int moveForwardOneBlock(int speed, float start_yaw,
        const rcj_maze::FloorPosition& startPosition,
        const rcj_maze::FloorPosition& goalPosition,
        rcj_maze::MazeMapper& mazeMapper); // 0:前進成功、1:チェックポイント、2:青、3:赤、4:黒、5:障害物回避後に次のタイル、6:障害物回避後に次の次のタイル、7:坂を検出して通過済み
    bool deployRescueKits(int q, String way);

    bool turnDegrees(float degree); // -180 ~ 180、LoPで中断したらfalse

    // 速度をPWM値(-255〜255)、角速度を度/秒で指定して弧を描く。
    // 正の角速度は右旋回、負の角速度は左旋回。制御周期ごとに呼び出す。
    void moveArc(int speed, float angularVelocity);

    void avoidObstacleControl(String way);
    // 0: 回避なし、1: 次のタイル中心へ復帰、2: 次の次のタイル中心へ復帰
    int avoidObstacle(float movedDistanceMm);
    /*
    Fusionでシミュレーションしたらこんな感じ↓
    1. 20mm後退
    2. 障害物ない側に15度超信地旋回
    3. 120mmもしくは、ない側のロードセルが反応するまで前進
    4. 正面を向く（15度旋回）
    5. 150mm前進
    6. ある側に15度旋回
    7. 110mm前進
    8. 正面を向く（15度旋回）
    9. 道中央に復帰関数(未実装)で道の中央に戻って
       ぶつかった前進関数のstartDistanceから300(mm)の倍数になるように前進（ちょっとだったら後退でもいい）
    */

    bool moveForwardMm(int speed, int range, float start_yaw);
    bool moveBackwardMm(int speed, int range, float start_yaw);

    // 地図上で坂と分かっている所を通過する（上り・下りはジャイロで判断）。
    // 坂の手前のタイル中心から呼び、坂を抜けた先のタイル中心で止まる。
    bool traverseSlope(int speed, float start_yaw);
    // 直近に検出・通過した坂の向き（+1: 上り、-1: 下り、0: なし）
    int lastSlopeDirection() const { return _lastSlopeDirection; }

    bool correctGyroYaw(int nowDir); // 後ろ下がって壁に機体押し付けて無理やりジャイロのyawのドリフトとかいうやつを修正する

    // 障害物回避後の移動結果。通常の結果(0〜4)と重複しない値を使う。
    static constexpr int kMoveResultObstacleNextTile = 5;
    static constexpr int kMoveResultObstacleSecondNextTile = 6;
    // moveForwardOneBlock中にジャイロで坂を検出し、坂を抜けた先のタイル中心まで進んだ。
    static constexpr int kMoveResultSlope = 7;

private:
    enum class SlopeTraverseResult
    {
        Finished,  // 坂を抜けてタイル中心で停止した
        Rejected,  // 坂ではなかった（階段など）。走行は継続できる
        Failed     // タイムアウトまたはスタートボタンによる中断
    };

    void updateSlopeDetector();
    // 坂の上にいると判定された後、坂を抜けてタイル中心に着くまで進む。
    SlopeTraverseResult finishSlopeTraversal(int speed, float start_yaw, unsigned long startTime);
    bool moveToTileCenterAfterSlope(int speed, float start_yaw, unsigned long startTime);

    slope::SlopeDetector _slopeDetector;
    int _lastSlopeDirection = 0;

    // 1マス前進して止まった後、行き過ぎ・足りない分を前方距離センサーで前後に調整する。
    // スタートボタンで中断されたときだけ false。
    bool adjustPositionAfterForward(float goalDistanceMm, float targetYaw);

    // 前方距離センサーの値を基準に、指定したタイル中心まで前進する。
    bool moveForwardToFrontDistance(int speed, float targetDistanceMm, float targetYaw);
    void beginIntermediateTileWallRecording(
        float targetDistanceMm,
        float targetYaw,
        const rcj_maze::FloorPosition& startPosition,
        const rcj_maze::FloorPosition& intermediatePosition,
        rcj_maze::MazeMapper& mazeMapper);
    void recordIntermediateTileWallIfReached();
    void clearIntermediateTileWallRecording();

    float _arcPreviousYaw = 0.0f;
    float _arcRateIntegral = 0.0f;
    unsigned long _arcPreviousTimeMs = 0;
    bool _arcRateControlInitialized = false;

    bool _intermediateTileWallRecordingEnabled = false;
    bool _intermediateTileWallRecorded = false;
    float _intermediateTileTargetDistanceMm = 0.0f;
    float _intermediateTileTargetYaw = 0.0f;
    float _followingTileDistanceMm = 300.0f;
    int _intermediateTileFloor = 0;
    int _intermediateTileX = 0;
    int _intermediateTileY = 0;
    int _intermediateTileDirection = 0;
    rcj_maze::MazeMapper* _intermediateTileMapper = nullptr;

};
} // namespace ControlRobot
