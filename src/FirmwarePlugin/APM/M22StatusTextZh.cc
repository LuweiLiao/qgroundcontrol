#include "M22StatusTextZh.h"

#include <QtCore/QHash>
#include <QtCore/QRegularExpression>

namespace M22StatusTextZh {

namespace {

bool containsCjk(const QString& text)
{
    for (const QChar ch : text) {
        const ushort u = ch.unicode();
        if ((u >= 0x4E00 && u <= 0x9FFF) || (u >= 0x3400 && u <= 0x4DBF)) {
            return true;
        }
    }
    return false;
}

QString translateModeName(const QString& mode)
{
    const QString m = mode.trimmed();
    const QString low = m.toLower();
    if (low == QLatin1String("altitude hold") || low == QLatin1String("althold") || low == QLatin1String("alt_hold")) {
        return QStringLiteral("定高模式 (AltHold)");
    }
    if (low == QLatin1String("stabilize")) {
        return QStringLiteral("自稳模式 (Stabilize)");
    }
    if (low == QLatin1String("loiter")) {
        return QStringLiteral("定点悬停 (Loiter)");
    }
    if (low == QLatin1String("land")) {
        return QStringLiteral("降落模式 (Land)");
    }
    if (low == QLatin1String("rtl")) {
        return QStringLiteral("返航模式 (RTL)");
    }
    if (low == QLatin1String("smartrtl") || low == QLatin1String("smart rtl") || low == QLatin1String("smart_rtl")) {
        return QStringLiteral("智能返航 (SmartRTL)");
    }
    if (low == QLatin1String("guided")) {
        return QStringLiteral("引导模式 (Guided)");
    }
    if (low == QLatin1String("auto")) {
        return QStringLiteral("自动航线 (Auto)");
    }
    if (low == QLatin1String("poshold") || low == QLatin1String("position hold")) {
        return QStringLiteral("位置保持 (PosHold)");
    }
    if (low == QLatin1String("brake")) {
        return QStringLiteral("刹车模式 (Brake)");
    }
    if (low == QLatin1String("tiltpos")) {
        return QStringLiteral("倾转定点 (TiltPos)");
    }
    if (low == QLatin1String("tiltcontact")) {
        return QStringLiteral("倾转接触 (TiltContact)");
    }
    if (low == QLatin1String("acro")) {
        return QStringLiteral("特技模式 (Acro)");
    }
    if (low == QLatin1String("drift")) {
        return QStringLiteral("漂移模式 (Drift)");
    }
    if (low == QLatin1String("sport")) {
        return QStringLiteral("运动模式 (Sport)");
    }
    if (low == QLatin1String("flip")) {
        return QStringLiteral("翻滚模式 (Flip)");
    }
    if (low == QLatin1String("autotune")) {
        return QStringLiteral("自动调参 (AutoTune)");
    }
    if (low == QLatin1String("flowhold") || low == QLatin1String("flow hold")) {
        return QStringLiteral("光流定点 (FlowHold)");
    }
    if (low == QLatin1String("circle")) {
        return QStringLiteral("绕圈模式 (Circle)");
    }
    if (low == QLatin1String("throw")) {
        return QStringLiteral("抛飞模式 (Throw)");
    }
    return m;
}

QString translateLioReason(const QString& reason)
{
    const QString r = reason.trimmed().toLower();
    if (r == QLatin1String("stream lost")) {
        return QStringLiteral("数据断流");
    }
    if (r == QLatin1String("rk fault")) {
        return QStringLiteral("机载电脑故障");
    }
    if (r == QLatin1String("ekf fault")) {
        return QStringLiteral("EKF 融合异常");
    }
    if (r == QLatin1String("not healthy")) {
        return QStringLiteral("健康状态异常");
    }
    if (r == QLatin1String("cal active") || r == QLatin1String("calibrating")) {
        return QStringLiteral("进入校准模式");
    }
    if (r == QLatin1String("no pose data")) {
        return QStringLiteral("无位姿数据");
    }
    if (r == QLatin1String("out of memory")) {
        return QStringLiteral("内存不足");
    }
    return reason.trimmed();
}

QString translateForcePose(const QString& pose)
{
    const QString p = pose.trimmed();
    if (p.contains(QLatin1String("level"), Qt::CaseInsensitive) || p.contains(QLatin1String("0 deg"))) {
        return QStringLiteral("水平 (0°)");
    }
    if (p.contains(QLatin1String("UP"), Qt::CaseInsensitive) || p.contains(QLatin1String("+90"))) {
        return QStringLiteral("机头朝上 (+90°)");
    }
    if (p.contains(QLatin1String("DOWN"), Qt::CaseInsensitive) || p.contains(QLatin1String("-90"))) {
        return QStringLiteral("机头朝下 (-90°)");
    }
    return p;
}

QString translateRcAxis(const QString& item)
{
    const QString low = item.trimmed().toLower();
    if (low == QLatin1String("throttle")) return QStringLiteral("油门");
    if (low == QLatin1String("roll")) return QStringLiteral("横滚");
    if (low == QLatin1String("pitch")) return QStringLiteral("俯仰");
    if (low == QLatin1String("yaw")) return QStringLiteral("航向");
    return item.trimmed();
}

QString translateVarianceName(const QString& name)
{
    const QString low = name.trimmed().toLower();
    if (low == QLatin1String("compass") || low == QLatin1String("mag")) return QStringLiteral("磁罗盘");
    if (low == QLatin1String("velocity") || low == QLatin1String("vel")) return QStringLiteral("速度");
    if (low == QLatin1String("position") || low == QLatin1String("pos")) return QStringLiteral("位置");
    if (low == QLatin1String("height") || low == QLatin1String("hgt")) return QStringLiteral("高度");
    if (low == QLatin1String("terrain")) return QStringLiteral("地形");
    if (low == QLatin1String("airspeed")) return QStringLiteral("空速");
    if (low == QLatin1String("optical flow") || low == QLatin1String("optflow")) return QStringLiteral("光流");
    return name.trimmed();
}

QString translateFailsafeType(const QString& type)
{
    const QString low = type.trimmed().toLower();
    if (low == QLatin1String("radio")) return QStringLiteral("遥控器");
    if (low == QLatin1String("gcs")) return QStringLiteral("地面站");
    if (low == QLatin1String("battery")) return QStringLiteral("电池");
    if (low == QLatin1String("terrain")) return QStringLiteral("地形");
    if (low == QLatin1String("ekf")) return QStringLiteral("EKF 定位");
    if (low == QLatin1String("deadreckon")) return QStringLiteral("航位推算");
    if (low == QLatin1String("adsb")) return QStringLiteral("ADSB 避障");
    return type.trimmed();
}

QString translateFailsafeAction(const QString& action)
{
    const QString a = action.trimmed();
    const QString low = a.toLower();
    if (low == QLatin1String("land") || low == QLatin1String("landing")) return QStringLiteral("正在降落");
    if (low == QLatin1String("rtl") || low == QLatin1String("returning to launch")) return QStringLiteral("正在返航");
    if (low == QLatin1String("smartrtl") || low == QLatin1String("smart rtl")) return QStringLiteral("智能返航");
    if (low == QLatin1String("disarm") || low == QLatin1String("disarmed")) return QStringLiteral("已上锁");
    if (low == QLatin1String("brake")) return QStringLiteral("刹车悬停");
    if (low == QLatin1String("althold") || low == QLatin1String("altitude hold")) return QStringLiteral("切入定高模式");
    if (low == QLatin1String("short event on")) return QStringLiteral("短时失联触发");
    if (low == QLatin1String("long event on")) return QStringLiteral("长时失联触发");
    if (low == QLatin1String("continue with mission")) return QStringLiteral("继续执行航线");
    if (low == QLatin1String("cleared")) return QStringLiteral("已解除");
    return a;
}

QString translateAuxPos(const QString& pos)
{
    if (pos == QLatin1String("HIGH")) return QStringLiteral("高位");
    if (pos == QLatin1String("MIDDLE")) return QStringLiteral("中位");
    if (pos == QLatin1String("LOW")) return QStringLiteral("低位");
    return pos;
}

QString translateLidarCalGateReasons(const QString& reasons)
{
    QString out = reasons;
    out.replace(QLatin1String("all_med"), QStringLiteral("总体残差"));
    out.replace(QLatin1String("worst_dir"), QStringLiteral("侧墙残差"));
    out.replace(QLatin1String("side"), QStringLiteral("侧墙残差"));
    out.replace(QLatin1String("med"), QStringLiteral("总体残差"));
    out.replace(QLatin1String("rot"), QStringLiteral("旋转修正"));
    out.replace(QLatin1String("trans"), QStringLiteral("平移修正"));
    out.replace(QLatin1String("grav"), QStringLiteral("重力夹角"));
    out.replace(QLatin1String("no_improve"), QStringLiteral("残差无改善"));
    return out;
}

QString translateAhrsSubReason(const QString& sub)
{
    const QString s = sub.trimmed();
    if (s == QLatin1String("waiting for home")) return QStringLiteral("等待设置起飞点 (Home)");
    if (s == QLatin1String("EKF3 still initialising")) return QStringLiteral("EKF3 正在初始化");
    if (s == QLatin1String("EKF3 waiting for GPS config data")) return QStringLiteral("EKF3 正在等待定位配置数据");
    if (s == QLatin1String("EKF3 not healthy")) return QStringLiteral("EKF3 状态异常");
    if (s == QLatin1String("not initialised")) return QStringLiteral("尚未初始化完成");
    if (s == QLatin1String("not using configured AHRS type")) return QStringLiteral("未运行在配置的 AHRS 估计器上");
    if (s.contains(QLatin1String("inconsistent"), Qt::CaseInsensitive)) {
        if (s.contains(QLatin1String("attitude"), Qt::CaseInsensitive)) return QStringLiteral("多核心姿态估计不一致");
        if (s.contains(QLatin1String("position"), Qt::CaseInsensitive)) return QStringLiteral("多核心位置估计不一致");
        if (s.contains(QLatin1String("velocity"), Qt::CaseInsensitive)) return QStringLiteral("多核心速度估计不一致");
    }
    if (s.contains(QLatin1String("Waiting for 3D fix"), Qt::CaseInsensitive)) return QStringLiteral("等待三维定位锁定");
    return translate(s);
}

QString translatePreArmBody(const QString& rawBody)
{
    const QString b = rawBody.trimmed();

    static const QHash<QString, QString> exactMap = {
        {QStringLiteral("LiDAR calibration active"), QStringLiteral("双雷达正在标定，禁止解锁")},
        {QStringLiteral("LIO2: not healthy"), QStringLiteral("双雷达定位 (LIO2) 未就绪或异常")},
        {QStringLiteral("VisOdom: not healthy"), QStringLiteral("外部视觉定位 (VISO) 未就绪或异常")},
        {QStringLiteral("Need Position Estimate"), QStringLiteral("缺少有效位置估计（请等待 LIO2 定位就绪）")},
        {QStringLiteral("Need Alt Estimate"), QStringLiteral("缺少有效高度估计")},
        {QStringLiteral("EKF attitude is bad"), QStringLiteral("EKF 姿态估计异常")},
        {QStringLiteral("AHRS not healthy"), QStringLiteral("姿态航向系统 (AHRS) 异常")},
        {QStringLiteral("AHRS: waiting for home"), QStringLiteral("AHRS 等待设置起飞点 (Home)")},
        {QStringLiteral("EKF3 still initialising"), QStringLiteral("EKF3 正在初始化")},
        {QStringLiteral("Compass not calibrated"), QStringLiteral("磁罗盘未校准")},
        {QStringLiteral("Compass not healthy"), QStringLiteral("磁罗盘异常")},
        {QStringLiteral("Gyros still calibrating"), QStringLiteral("陀螺仪正在校准，请保持静止")},
        {QStringLiteral("RC not calibrated"), QStringLiteral("遥控器尚未校准")},
        {QStringLiteral("Check Firmware or FRAME_CLASS"), QStringLiteral("请检查飞控固件或机架参数 FRAME_CLASS")},
        {QStringLiteral("Throttle"), QStringLiteral("油门未归零或超出安全范围")},
        {QStringLiteral("Throttle is not zero"), QStringLiteral("油门未归零，请拉低油门杆")},
        {QStringLiteral("Throttle below Failsafe"), QStringLiteral("油门低于失控保护阈值")},
        {QStringLiteral("Throttle too high"), QStringLiteral("油门过高，请拉低油门杆")},
        {QStringLiteral("RC not found"), QStringLiteral("未检测到遥控器信号")},
        {QStringLiteral("RC calibrating"), QStringLiteral("遥控器正在校准")},
        {QStringLiteral("Radio failsafe on"), QStringLiteral("遥控器失控保护已触发")},
        {QStringLiteral("GCS failsafe on"), QStringLiteral("地面站通信失控保护已触发")},
        {QStringLiteral("Battery failsafe"), QStringLiteral("电池低电保护已触发")},
        {QStringLiteral("Safety Switch"), QStringLiteral("硬件安全开关未解除")},
        {QStringLiteral("Hardware safety switch"), QStringLiteral("硬件安全开关未解除")},
        {QStringLiteral("Disarm Switch on"), QStringLiteral("遥控器上锁开关处于锁定位置")},
        {QStringLiteral("Motors Emergency Stopped"), QStringLiteral("电机紧急停机开关已激活")},
        {QStringLiteral("Motor Interlock Enabled"), QStringLiteral("电机互锁开关处于开启状态")},
        {QStringLiteral("Motor Interlock not configured"), QStringLiteral("电机互锁未配置")},
        {QStringLiteral("Interlock/E-Stop Conflict"), QStringLiteral("电机互锁与急停开关冲突")},
        {QStringLiteral("Leaning"), QStringLiteral("机身倾斜过大，请水平放置")},
        {QStringLiteral("System not initialised"), QStringLiteral("飞控系统尚未初始化完成")},
        {QStringLiteral("3D Accel calibration needed"), QStringLiteral("需要先完成加速度计三维校准")},
        {QStringLiteral("Accels calibrated requires reboot"), QStringLiteral("加速度计校准完成，请重启飞控")},
        {QStringLiteral("Accels inconsistent"), QStringLiteral("多加速度计读数不一致")},
        {QStringLiteral("Accels not healthy"), QStringLiteral("加速度计异常")},
        {QStringLiteral("Gyros inconsistent"), QStringLiteral("多陀螺仪读数不一致")},
        {QStringLiteral("Gyros not calibrated"), QStringLiteral("陀螺仪未校准")},
        {QStringLiteral("Gyros not healthy"), QStringLiteral("陀螺仪异常")},
        {QStringLiteral("Altitude disparity"), QStringLiteral("气压计高度读数偏差过大")},
        {QStringLiteral("Compasses inconsistent"), QStringLiteral("多磁罗盘读数不一致")},
        {QStringLiteral("Compass offsets too high"), QStringLiteral("磁罗盘零偏过大")},
        {QStringLiteral("Compass calibrated requires reboot"), QStringLiteral("磁罗盘校准完成，请重启飞控")},
        {QStringLiteral("Compass calibration running"), QStringLiteral("磁罗盘校准正在进行中")},
        {QStringLiteral("Logging failed"), QStringLiteral("飞控黑匣子日志写入失败")},
        {QStringLiteral("Logging not started"), QStringLiteral("飞控黑匣子日志未启动")},
        {QStringLiteral("No SD card"), QStringLiteral("飞控未检测到 SD 卡")},
        {QStringLiteral("Downloading logs"), QStringLiteral("正在下载飞控日志，暂不可解锁")},
        {QStringLiteral("Fence enabled, need position estimate"), QStringLiteral("地理围栏已开启，但缺少有效位置估计")},
        {QStringLiteral("CrashDump data detected"), QStringLiteral("检测到上次飞控崩溃转储记录")},
        {QStringLiteral("Duplicate Aux Switch Options"), QStringLiteral("遥控器辅助通道功能开关重复配置")},
        {QStringLiteral("GPS glitching"), QStringLiteral("GPS 信号跳变异常")},
        {QStringLiteral("High GPS HDOP"), QStringLiteral("GPS 精度因子 (HDOP) 过高")},
        {QStringLiteral("Check FS_THR_VALUE"), QStringLiteral("请检查油门失控保护参数 FS_THR_VALUE")},
        {QStringLiteral("Check ACRO_BAL_ROLL/PITCH"), QStringLiteral("请检查参数 ACRO_BAL_ROLL/PITCH")},
        {QStringLiteral("Check PILOT_SPD_UP"), QStringLiteral("请检查上升速度参数 PILOT_SPD_UP")},
        {QStringLiteral("Check Object Avoidance"), QStringLiteral("请检查避障模块状态")},
        {QStringLiteral("Invalid MultiCopter FRAME_CLASS"), QStringLiteral("机架类型参数 FRAME_CLASS 无效")},
        {QStringLiteral("IOMCU is unhealthy"), QStringLiteral("飞控协处理器 (IOMCU) 异常")},
        {QStringLiteral("Batch sampling requires reboot"), QStringLiteral("振动采样配置生效需要重启飞控")},
        {QStringLiteral("temperature cal running"), QStringLiteral("IMU 温补校准正在运行")},
        {QStringLiteral("Param storage failed"), QStringLiteral("参数存储器读写失败")},
        {QStringLiteral("parameter storage full"), QStringLiteral("参数存储空间已满")},
        {QStringLiteral("Mode requires mission"), QStringLiteral("当前模式需要有效航线任务")},
        {QStringLiteral("no rangefinder"), QStringLiteral("未检测到测距仪")},
        {QStringLiteral("no terrain data"), QStringLiteral("缺少地形数据")},
        {QStringLiteral("Waiting for auxiliary authorisation"), QStringLiteral("正在等待外部解锁授权")},
        {QStringLiteral("Auxiliary authorisation refused"), QStringLiteral("外部解锁授权被拒绝")},
        {QStringLiteral("ADSB threat detected"), QStringLiteral("检测到 ADSB 空域冲突威胁")},
    };

    if (const auto it = exactMap.constFind(b); it != exactMap.constEnd()) {
        return it.value();
    }

    QRegularExpressionMatch m;

    static const QRegularExpression reEkfVar(QStringLiteral("^EKF (.+) variance$"));
    if ((m = reEkfVar.match(b)).hasMatch()) {
        return QStringLiteral("EKF %1方差超限").arg(translateVarianceName(m.captured(1)));
    }

    static const QRegularExpression reLioSub(QStringLiteral("^LIO2:\\s*(.+)$"));
    if ((m = reLioSub.match(b)).hasMatch()) {
        return QStringLiteral("双雷达定位 (LIO2)：%1").arg(translateLioReason(m.captured(1)));
    }

    static const QRegularExpression reVisoSub(QStringLiteral("^VisOdom:\\s*(.+)$"));
    if ((m = reVisoSub.match(b)).hasMatch()) {
        return QStringLiteral("外部视觉定位 (VISO)：%1").arg(translateLioReason(m.captured(1)));
    }

    static const QRegularExpression reAhrsSub(QStringLiteral("^AHRS:\\s*(.+)$"));
    if ((m = reAhrsSub.match(b)).hasMatch()) {
        return QStringLiteral("AHRS：%1").arg(translateAhrsSubReason(m.captured(1)));
    }

    static const QRegularExpression reBaroSub(QStringLiteral("^Baro:\\s*(.+)$"));
    if ((m = reBaroSub.match(b)).hasMatch()) {
        const QString sub = m.captured(1).trimmed();
        if (sub.compare(QLatin1String("not healthy"), Qt::CaseInsensitive) == 0 ||
            sub.compare(QLatin1String("unhealthy"), Qt::CaseInsensitive) == 0) {
            return QStringLiteral("气压计状态异常");
        }
        return QStringLiteral("气压计异常：%1").arg(sub);
    }

    static const QRegularExpression reModeNotArm(QStringLiteral("^(.+) mode not armable$"));
    if ((m = reModeNotArm.match(b)).hasMatch()) {
        return QStringLiteral("%1不允许直接解锁").arg(translateModeName(m.captured(1)));
    }

    static const QRegularExpression reBelowFs(QStringLiteral("^(.+) below failsafe$"), QRegularExpression::CaseInsensitiveOption);
    if ((m = reBelowFs.match(b)).hasMatch()) {
        return QStringLiteral("%1低于失控保护阈值").arg(translateRcAxis(m.captured(1)));
    }

    static const QRegularExpression reTooHigh(QStringLiteral("^(.+) too high$"), QRegularExpression::CaseInsensitiveOption);
    if ((m = reTooHigh.match(b)).hasMatch()) {
        return QStringLiteral("%1输入过高").arg(translateRcAxis(m.captured(1)));
    }

    static const QRegularExpression reNotNeutral(QStringLiteral("^(.+) \\(RC(\\d+)\\) is not neutral$"));
    if ((m = reNotNeutral.match(b)).hasMatch()) {
        return QStringLiteral("%1（通道 RC%2）未回中").arg(translateRcAxis(m.captured(1)), m.captured(2));
    }

    static const QRegularExpression reGyroRate(QStringLiteral("^Gyro (\\d+) rate (\\d+)Hz < loop rate\\*([0-9.]+) (\\d+)Hz$"));
    if ((m = reGyroRate.match(b)).hasMatch()) {
        return QStringLiteral("陀螺仪 %1 采样率过低（%2 Hz < 要求 %3 Hz）")
            .arg(m.captured(1), m.captured(2), m.captured(4));
    }

    static const QRegularExpression reCompassUnhealthy(QStringLiteral("^Compass (\\d+) not healthy$"));
    if ((m = reCompassUnhealthy.match(b)).hasMatch()) {
        return QStringLiteral("磁罗盘 %1 状态异常").arg(m.captured(1));
    }

    static const QRegularExpression reMagField(QStringLiteral("^Check mag field"));
    if (reMagField.match(b).hasMatch()) {
        return QStringLiteral("环境磁场异常，请检查磁干扰（%1）").arg(b);
    }

    static const QRegularExpression reBoardVolt(QStringLiteral("^Board \\(([0-9.]+)v\\) out of range ([0-9.]+)-([0-9.]+)v$"));
    if ((m = reBoardVolt.match(b)).hasMatch()) {
        return QStringLiteral("飞控供电电压异常（%1 V，正常范围 %2–%3 V）")
            .arg(m.captured(1), m.captured(2), m.captured(3));
    }

    static const QRegularExpression reServoVolt(QStringLiteral("^Servo voltage to low \\(([0-9.]+)v < ([0-9.]+)v\\)$"));
    if ((m = reServoVolt.match(b)).hasMatch()) {
        return QStringLiteral("舵机供电电压过低（%1 V < %2 V）").arg(m.captured(1), m.captured(2));
    }

    static const QRegularExpression reMainLoop(QStringLiteral("^Main loop slow \\((\\d+)Hz < (\\d+)Hz\\)$"));
    if ((m = reMainLoop.match(b)).hasMatch()) {
        return QStringLiteral("飞控主循环过慢（%1 Hz < %2 Hz）").arg(m.captured(1), m.captured(2));
    }

    static const QRegularExpression reBattLow(QStringLiteral("^Battery (\\d+) (.+)$"));
    if ((m = reBattLow.match(b)).hasMatch()) {
        const QString detail = m.captured(2);
        if (detail.contains(QLatin1String("voltage"), Qt::CaseInsensitive)) {
            return QStringLiteral("电池 %1 电压低于解锁门限").arg(m.captured(1));
        }
        if (detail.contains(QLatin1String("remaining"), Qt::CaseInsensitive) ||
            detail.contains(QLatin1String("capacity"), Qt::CaseInsensitive)) {
            return QStringLiteral("电池 %1 剩余电量不足").arg(m.captured(1));
        }
        if (detail.contains(QLatin1String("unhealthy"), Qt::CaseInsensitive) ||
            detail.contains(QLatin1String("not healthy"), Qt::CaseInsensitive)) {
            return QStringLiteral("电池 %1 监测异常").arg(m.captured(1));
        }
        return QStringLiteral("电池 %1 异常：%2").arg(m.captured(1), detail);
    }

    static const QRegularExpression reGps(QStringLiteral("^GPS (\\d+):\\s*(.+)$"));
    if ((m = reGps.match(b)).hasMatch()) {
        const QString detail = m.captured(2).trimmed();
        if (detail.compare(QLatin1String("Bad fix"), Qt::CaseInsensitive) == 0) {
            return QStringLiteral("GPS %1 未获得有效定位").arg(m.captured(1));
        }
        if (detail.compare(QLatin1String("not healthy"), Qt::CaseInsensitive) == 0) {
            return QStringLiteral("GPS %1 状态异常").arg(m.captured(1));
        }
        return QStringLiteral("GPS %1：%2").arg(m.captured(1), detail);
    }

    static const QRegularExpression reBadParam(QStringLiteral("^Bad parameter:\\s*(.+)$"));
    if ((m = reBadParam.match(b)).hasMatch()) {
        return QStringLiteral("参数配置无效：%1").arg(m.captured(1));
    }

    static const QRegularExpression reMotors(QStringLiteral("^Motors:\\s*(.+)$"));
    if ((m = reMotors.match(b)).hasMatch()) {
        return QStringLiteral("电机检查未通过：%1").arg(m.captured(1));
    }

    static const QRegularExpression reModeConflict(QStringLiteral("^Mode channel and RC(\\d+)_OPTION conflict$"));
    if ((m = reModeConflict.match(b)).hasMatch()) {
        return QStringLiteral("模式通道与 RC%1_OPTION 功能冲突").arg(m.captured(1));
    }

    static const QRegularExpression reInternalErr(QStringLiteral("^Internal errors (.+)$"));
    if ((m = reInternalErr.match(b)).hasMatch()) {
        return QStringLiteral("飞控内部错误：%1").arg(m.captured(1));
    }

    return b;
}

}  // namespace

bool isPreArmMessage(const QString& text)
{
    return text.startsWith(QStringLiteral("PreArm")) ||
           text.startsWith(QStringLiteral("preflight"), Qt::CaseInsensitive) ||
           text.startsWith(QStringLiteral("起飞前检查"));
}

QString translate(const QString& raw)
{
    const QString t = raw.trimmed();
    if (t.isEmpty() || containsCjk(t)) {
        return raw;
    }

    // -----------------------------------------------------------------------
    // 0. PreArm / Arm checks
    // -----------------------------------------------------------------------
    if (t.startsWith(QLatin1String("PreArm:"))) {
        return QStringLiteral("起飞前检查：") + translatePreArmBody(t.mid(7));
    }
    if (t.startsWith(QLatin1String("Arm:"))) {
        return QStringLiteral("解锁检查：") + translatePreArmBody(t.mid(4));
    }

    // -----------------------------------------------------------------------
    // 1. Exact matches (fast O(1) lookup for high-frequency M22/RK/APM texts)
    // -----------------------------------------------------------------------
    static const QHash<QString, QString> exactMap = {
        // M22 EKF failover & source switching
        {QStringLiteral("M22 EKF: LIO2 lost >1.5s -> SRC3 Baro + AltHold"),
         QStringLiteral("M22 导航：双雷达定位丢失超 1.5 秒，已切气压计+纯陀螺并转定高模式")},
        {QStringLiteral("M22 EKF: LIO2 EKF fault >2.5s -> SRC3 Baro + AltHold"),
         QStringLiteral("M22 导航：双雷达融合异常超 2.5 秒，已切气压计+纯陀螺并转定高模式")},
        {QStringLiteral("M22 EKF: LIO2 lost >1.5s (no MoCap) -> failsafe"),
         QStringLiteral("M22 导航：双雷达定位丢失超 1.5 秒（无动捕），已触发定位保护")},
        {QStringLiteral("M22 EKF: switched to SRC3 Baro+Gyro"),
         QStringLiteral("M22 导航：融合源已切换至 SRC3（气压计高度 + 纯陀螺航向）")},
        {QStringLiteral("M22 EKF: LIO2 healthy on ground -> SRC1 LIO2"),
         QStringLiteral("M22 导航：地面双雷达定位已恢复，自动切回 SRC1 (LIO2)")},

        // M22 Tilt / Auto-level / 6DoF / Modes
        {QStringLiteral("M22: levelling to zero (EKF failsafe)"),
         QStringLiteral("M22 变姿：定位保护触发，机身姿态正在自动回零")},
        {QStringLiteral("M22: levelling before landing"),
         QStringLiteral("M22 变姿：降落前机身姿态正在自动回零")},
        {QStringLiteral("M22: rear propeller near limit, tilt stopped"),
         QStringLiteral("M22 变姿：后桨推力接近极限，已停止继续倾转")},
        {QStringLiteral("M22: Stick -> 6DoF Translation"),
         QStringLiteral("M22 控制：摇杆已切换为六自由度平移")},
        {QStringLiteral("M22: Stick -> Attitude Angle"),
         QStringLiteral("M22 控制：摇杆已切换为常规姿态角控制")},
        {QStringLiteral("M22: 6DoF Trans ON (check TTLT_ENABLE/LAT_EN)"),
         QStringLiteral("M22 控制：六自由度平移开关已开启（请检查 TTLT_ENABLE / TTLT_LAT_EN）")},
        {QStringLiteral("M22: TiltPos needs the M22 frame"),
         QStringLiteral("M22 提示：倾转定点 (TiltPos) 需要 M22 三旋翼机架配置")},
        {QStringLiteral("M22: TiltPos needs TTLT_ENABLE and TTLT_LAT_EN"),
         QStringLiteral("M22 提示：倾转定点 (TiltPos) 需要开启变姿与横向控制（TTLT_ENABLE / TTLT_LAT_EN）")},
        {QStringLiteral("M22: TiltPos needs MOT_ALC_EN=1 and MOT_ALC_F3D=1"),
         QStringLiteral("M22 提示：倾转定点 (TiltPos) 需要开启三维控制分配（MOT_ALC_EN=1、MOT_ALC_F3D=1）")},
        {QStringLiteral("M22: TiltContact needs the M22 frame"),
         QStringLiteral("M22 提示：倾转接触 (TiltContact) 需要 M22 三旋翼机架配置")},
        {QStringLiteral("M22: TiltContact needs TTLT_ENABLE and TTLT_LAT_EN"),
         QStringLiteral("M22 提示：倾转接触 (TiltContact) 需要开启变姿与横向控制（TTLT_ENABLE / TTLT_LAT_EN）")},
        {QStringLiteral("M22: TiltContact needs MOT_ALC_EN=1 and MOT_ALC_F3D=1"),
         QStringLiteral("M22 提示：倾转接触 (TiltContact) 需要开启三维控制分配（MOT_ALC_EN=1、MOT_ALC_F3D=1）")},
        {QStringLiteral("M22: TiltContact needs SERIALn_PROTOCOL=51"),
         QStringLiteral("M22 提示：倾转接触 (TiltContact) 需要配置力传感器串口（SERIALn_PROTOCOL=51）")},
        {QStringLiteral("M22: TiltContact needs online force sensor"),
         QStringLiteral("M22 提示：倾转接触 (TiltContact) 需要力传感器在线")},
        {QStringLiteral("Tilt servo returning to zero"),
         QStringLiteral("M22 变姿：舵机正在自动回零")},
        {QStringLiteral("Tilt servo pitch at zero"),
         QStringLiteral("M22 变姿：俯仰倾转角已回零")},
        {QStringLiteral("Tilt servo return to zero cancelled"),
         QStringLiteral("M22 变姿：已取消自动回零")},
        {QStringLiteral("Tilt servo pitch upper limit reached"),
         QStringLiteral("M22 变姿：已到达俯仰倾转上限")},
        {QStringLiteral("Tilt servo pitch lower limit reached"),
         QStringLiteral("M22 变姿：已到达俯仰倾转下限")},
        {QStringLiteral("Tilt servo center pitch stick first"),
         QStringLiteral("M22 变姿：请先将变姿杆回中")},
        {QStringLiteral("Tilt servo center pitch stick to enable"),
         QStringLiteral("M22 变姿：请先将变姿杆回中以启用变姿控制")},
        {QStringLiteral("Tilt servo lower return switch for manual pitch"),
         QStringLiteral("M22 变姿：请先将回零开关拨回低位再手动变姿")},
        {QStringLiteral("Tilt limited: yaw first to learn compass bias"),
         QStringLiteral("M22 变姿：倾转受限，请先转动航向学习罗盘偏置")},
        {QStringLiteral("Tilt: compass bias observable, full tilt allowed"),
         QStringLiteral("M22 变姿：罗盘偏置已收敛，允许全行程倾转")},

        // M22 Contact / Force Sensor / ForceCal / CG
        {QStringLiteral("Force sensor: online"), QStringLiteral("力传感器：已在线")},
        {QStringLiteral("Force sensor: lost"), QStringLiteral("力传感器：连接丢失！")},
        {QStringLiteral("Force sensor: no reply"), QStringLiteral("力传感器：通信无应答")},
        {QStringLiteral("M22 Contact: ready"), QStringLiteral("M22 接触：已就绪，可推进接触")},
        {QStringLiteral("M22 Contact: detaching"), QStringLiteral("M22 接触：正在平稳脱离墙面")},
        {QStringLiteral("M22 Contact: detached"), QStringLiteral("M22 接触：已脱离接触")},
        {QStringLiteral("M22 Contact: detach before tilting"), QStringLiteral("M22 接触：请先脱离接触后再变姿")},
        {QStringLiteral("M22 Contact: lost! Center pitch stick"), QStringLiteral("M22 接触：意外失接触！请将俯仰杆回中")},
        {QStringLiteral("M22 Contact: force sensor fault - hold"), QStringLiteral("M22 接触：力传感器故障，已保持当前位置")},
        {QStringLiteral("M22 Contact: sensor recovered"), QStringLiteral("M22 接触：力传感器已恢复正常")},
        {QStringLiteral("M22 Contact: auto approach started"), QStringLiteral("M22 接触：已启动自动进给与法向对正")},
        {QStringLiteral("M22 Contact: auto approach stopped"), QStringLiteral("M22 接触：已停止自动进给")},
        {QStringLiteral("M22 Contact: waiting valid target"), QStringLiteral("M22 接触：等待有效目标面锁定")},
        {QStringLiteral("M22 Contact: final dock (attitude locked)"), QStringLiteral("M22 接触：末段贴靠，姿态已冻结")},
        {QStringLiteral("M22 Contact: pipe too thin"), QStringLiteral("M22 接触：目标管道半径过小，拒绝贴靠")},
        {QStringLiteral("M22 Contact: auto approach max travel"), QStringLiteral("M22 接触：已达自动进给最大行程，暂停等待")},
        {QStringLiteral("M22 Contact: detaching (pitch relax)"), QStringLiteral("M22 接触：正在释放俯仰力矩并平稳脱离")},
        {QStringLiteral("M22 Contact: release pitch stick to reset"), QStringLiteral("M22 接触：请先将俯仰杆回中以复位")},
        {QStringLiteral("M22 Contact: yaw follow at 8deg limit"), QStringLiteral("M22 接触：偏航跟随已达 8° 限幅")},
        {QStringLiteral("M22 Contact: attitude freeze released"), QStringLiteral("M22 接触：接触姿态冻结已释放")},
        {QStringLiteral("M22 ForceCal: cancelled"), QStringLiteral("力传感器校准：已取消")},
        {QStringLiteral("M22 ForceCal: disarm first"), QStringLiteral("力传感器校准：请先上锁后再校准")},
        {QStringLiteral("M22 ForceCal: force sensor offline"), QStringLiteral("力传感器校准：力传感器离线")},
        {QStringLiteral("M22 ForceCal: place level (0 deg) and confirm"),
         QStringLiteral("力传感器校准：请水平放置机身（0°）后确认采样")},
        {QStringLiteral("M22 ForceCal: aborted (armed)"), QStringLiteral("力传感器校准：飞机已解锁，校准中止")},
        {QStringLiteral("M22 ForceCal: timed out"), QStringLiteral("力传感器校准：等待超时，已退出")},
        {QStringLiteral("M22 ForceCal: failed (sensor lost)"), QStringLiteral("力传感器校准：失败（力传感器断连）")},
        {QStringLiteral("M22 ForceCal: hold still..."), QStringLiteral("力传感器校准：请保持机身静止…")},
        {QStringLiteral("M22 ForceCal: unstable, retry pose"), QStringLiteral("力传感器校准：机身晃动，请重新采样当前姿态")},
        {QStringLiteral("M22 ForceCal: level OK, place nose UP (+90 deg)"),
         QStringLiteral("力传感器校准：水平姿态完成，请将机头朝上（+90°）")},
        {QStringLiteral("M22 ForceCal: +90 OK, place nose DOWN (-90 deg)"),
         QStringLiteral("力传感器校准：朝上姿态完成，请将机头朝下（-90°）")},
        {QStringLiteral("M22 ForceCal: low samples, retry pose"), QStringLiteral("力传感器校准：有效采样数不足，请重试当前姿态")},
        {QStringLiteral("M22 ForceCal: failed (poor pose separation)"),
         QStringLiteral("力传感器校准：失败（各姿态角度区分度不足）")},
        {QStringLiteral("M22 CG: started, hold 0deg hover ~5s"),
         QStringLiteral("M22 重心估计：已启动，请保持 0° 悬停约 5 秒")},
        {QStringLiteral("M22 CG: low 0deg rear margin, shift mass aft"),
         QStringLiteral("M22 重心估计：0° 悬停后桨推力余量偏低，建议重心适当后移")},
        {QStringLiteral("M22 CG: rejected (not flying)"), QStringLiteral("M22 重心估计：已拒绝（飞机未在空中）")},
        {QStringLiteral("M22 CG: rejected (need TiltPos)"), QStringLiteral("M22 重心估计：已拒绝（需在 TiltPos 模式下进行）")},
        {QStringLiteral("M22 CG: rejected (wrench alloc off)"), QStringLiteral("M22 重心估计：已拒绝（控制分配未开启）")},
        {QStringLiteral("M22 CG: rejected (force sensor stale)"), QStringLiteral("M22 重心估计：已拒绝（力传感器数据过期）")},

        // RK3588S / Dual MID-360 / FAST-LIO2 / LidarCal
        {QStringLiteral("M22 RK: Onboard computer started"), QStringLiteral("机载电脑：RK3588S 已启动")},
        {QStringLiteral("M22 RK: FCU link established"), QStringLiteral("机载电脑：已与飞控建立通信")},
        {QStringLiteral("M22 RK: Both MID360 ready, PTP locked"),
         QStringLiteral("机载电脑：双 MID-360 雷达就绪，PTP 时间同步已锁相")},
        {QStringLiteral("M22 RK: Waiting for dual MID360"), QStringLiteral("机载电脑：正在等待双 MID-360 雷达上线…")},
        {QStringLiteral("M22 RK: Waiting for PTP sync"), QStringLiteral("机载电脑：正在等待双雷达 PTP 时间同步…")},
        {QStringLiteral("M22 RK: Switching to calibration"), QStringLiteral("机载电脑：正在切换至双雷达外参校准模式")},
        {QStringLiteral("M22 RK: Restarting localization"), QStringLiteral("机载电脑：正在重启 FAST-LIO2 定位服务")},
        {QStringLiteral("M22 LIO: Initializing, keep still"), QStringLiteral("激光定位：正在初始化，请保持机身静止")},
        {QStringLiteral("M22 LIO: Ready 50Hz, dual lidar, PTP OK"),
         QStringLiteral("激光定位：已就绪（50 Hz 双雷达 + PTP 同步正常）")},
        {QStringLiteral("M22 LIO: Localization lost"), QStringLiteral("激光定位：定位已丢失！")},
        {QStringLiteral("M22 LIO: Localization recovered"), QStringLiteral("激光定位：定位已恢复正常")},
        {QStringLiteral("M22 LIO: Left lidar lost"), QStringLiteral("激光定位：左雷达数据丢失（当前单雷达降级）")},
        {QStringLiteral("M22 LIO: Right lidar lost"), QStringLiteral("激光定位：右雷达数据丢失（当前单雷达降级）")},
        {QStringLiteral("M22 LIO: PTP sync lost"), QStringLiteral("激光定位：双雷达 PTP 时间同步丢失")},
        {QStringLiteral("M22 LIO: Degraded, low features"), QStringLiteral("激光定位：定位降级，环境激光特征点不足")},
        {QStringLiteral("M22 LIO: EKF origin mismatch"), QStringLiteral("激光定位：飞控 EKF 原点不一致！")},
        {QStringLiteral("M22 LIO: Bridge started while armed, TX inhibited"),
         QStringLiteral("激光定位：解锁状态下桥接启动，已禁发定位以防跳变")},
        {QStringLiteral("M22 LIO: Restarted while armed, TX inhibited"),
         QStringLiteral("激光定位：飞行中算法重启，已禁发定位以防跳变")},
        {QStringLiteral("M22 LIO: Disarmed, restart lock cleared"),
         QStringLiteral("激光定位：已上锁，重启禁发锁已自动解除")},
        {QStringLiteral("M22 LIO: Persistent jump detected, TX stopped"),
         QStringLiteral("激光定位：检测到持续位姿跳变，已立即停止发送")},
        {QStringLiteral("M22 LIO: Disarmed jump recovered, origin reset"),
         QStringLiteral("激光定位：地面跳变已自动恢复，原点已重置")},
        {QStringLiteral("M22 LIO: New cal init failed, rolling back"),
         QStringLiteral("激光定位：新外参初始化失败，正在自动回退旧外参")},
        {QStringLiteral("M22 LIO: Failed to start LIO service"), QStringLiteral("激光定位：FAST-LIO2 服务启动失败")},
        {QStringLiteral("M22 LIO: Failed to restore LIO service"), QStringLiteral("激光定位：FAST-LIO2 服务恢复失败")},
        {QStringLiteral("M22 LIO: Cal corrupt, using relative fallback"), QStringLiteral("激光定位：活动外参损坏，已回退默认相对外参")},
        {QStringLiteral("M22 LIO: No previous cal to rollback"), QStringLiteral("激光定位：无历史外参可供回退")},

        {QStringLiteral("M22 LidarCal: Aborted, vehicle armed"), QStringLiteral("双雷达校准：飞机已解锁，校准中止")},
        {QStringLiteral("M22 LidarCal: Aborted armed"), QStringLiteral("双雷达校准：飞机已解锁，校准中止")},
        {QStringLiteral("M22 LidarCal: Aborted before commit: FCU unsafe"),
         QStringLiteral("双雷达校准：保存前飞控状态不安全，已中止")},
        {QStringLiteral("M22 LidarCal: Cancelled by GCS"), QStringLiteral("双雷达校准：地面站已取消校准")},
        {QStringLiteral("M22 LidarCal: Cancelled"), QStringLiteral("双雷达校准：已取消校准")},
        {QStringLiteral("M22 LidarCal: FCU heartbeat lost"), QStringLiteral("双雷达校准：飞控心跳丢失")},
        {QStringLiteral("M22 LidarCal: FCU heartbeat lost, cannot start"),
         QStringLiteral("双雷达校准：飞控心跳丢失，无法启动")},
        {QStringLiteral("M22 LidarCal: Vehicle armed, disarm first"), QStringLiteral("双雷达校准：飞机已解锁，请先上锁")},
        {QStringLiteral("M22 LidarCal: Disarm first"), QStringLiteral("双雷达校准：请先上锁后再校准")},
        {QStringLiteral("M22 LidarCal: Session already active"), QStringLiteral("双雷达校准：校准会话已在运行中")},
        {QStringLiteral("M22 LidarCal: Dual MID360 or PTP not ready"),
         QStringLiteral("双雷达校准：双 MID-360 雷达或 PTP 同步未就绪")},
        {QStringLiteral("M22 LidarCal: Dual MID-360 or PTP not ready"),
         QStringLiteral("双雷达校准：双 MID-360 雷达或 PTP 同步未就绪")},
        {QStringLiteral("M22 LidarCal: Owned by another GCS"), QStringLiteral("双雷达校准：当前校准由另一台地面站占用")},
        {QStringLiteral("M22 LidarCal: Session owned by another GCS"),
         QStringLiteral("双雷达校准：当前校准由另一台地面站占用")},
        {QStringLiteral("M22 LidarCal: Service start failed"), QStringLiteral("双雷达校准：机载校准服务启动失败")},
        {QStringLiteral("M22 LidarCal: Cal daemon IPC timeout"), QStringLiteral("双雷达校准：机载校准进程通信超时")},
        {QStringLiteral("M22 LidarCal: Cal daemon start timeout"), QStringLiteral("双雷达校准：机载校准进程启动超时")},
        {QStringLiteral("M22 LidarCal: Cal daemon lost, restoring"),
         QStringLiteral("双雷达校准：校准进程断连，正在恢复定位")},
        {QStringLiteral("M22 LidarCal: Idle timeout, restoring"),
         QStringLiteral("双雷达校准：长时间无操作超时，正在恢复定位")},
        {QStringLiteral("M22 LidarCal: Started. Place level 0deg, confirm"),
         QStringLiteral("双雷达校准：已开始，请水平放置机身（0°）后点击确认")},
        {QStringLiteral("M22 LidarCal: Pose mismatch, wait for prompt"),
         QStringLiteral("双雷达校准：姿态序号不匹配，请等待界面提示")},
        {QStringLiteral("M22 LidarCal: LiDAR or PTP lost"), QStringLiteral("双雷达校准：雷达或 PTP 同步丢失")},
        {QStringLiteral("M22 LidarCal: Hold aircraft still before confirm"),
         QStringLiteral("双雷达校准：请保持机身静止后再确认")},
        {QStringLiteral("M22 LidarCal: Solving 4-pose..."), QStringLiteral("双雷达校准：正在联合解算四姿态外参…")},
        {QStringLiteral("M22 LidarCal: Solving 4-pose extrinsics..."),
         QStringLiteral("双雷达校准：正在联合解算四姿态外参…")},

        // ArduPilot Core EKF / Failsafe / Status
        {QStringLiteral("EKF Failsafe"), QStringLiteral("EKF 定位保护已触发！")},
        {QStringLiteral("EKF Failsafe Cleared"), QStringLiteral("EKF 定位保护已解除")},
        {QStringLiteral("EKF variance: over thresholds"), QStringLiteral("EKF 定位方差超限！")},
        {QStringLiteral("EKF variance: position lost"), QStringLiteral("EKF 位置估计丢失！")},
        {QStringLiteral("Vibration compensation ON"), QStringLiteral("高振动补偿模式已开启")},
        {QStringLiteral("Vibration compensation OFF"), QStringLiteral("高振动补偿模式已关闭")},
        {QStringLiteral("EKF3: origin already set"), QStringLiteral("EKF3：局部原点已设置")},
        {QStringLiteral("EKF3 waiting for GPS config data"), QStringLiteral("EKF3 正在等待定位配置数据")},
        {QStringLiteral("EKF3 not enough memory"), QStringLiteral("EKF3 内存不足！")},
        {QStringLiteral("EKF3 allocation failed"), QStringLiteral("EKF3 内存分配失败！")},
        {QStringLiteral("AHRS: EKF3 active"), QStringLiteral("姿态系统：EKF3 已激活")},
        {QStringLiteral("ArduPilot Ready"), QStringLiteral("飞控系统已就绪")},
        {QStringLiteral("Arming motors"), QStringLiteral("电机已解锁")},
        {QStringLiteral("Disarming motors"), QStringLiteral("电机已上锁")},
        {QStringLiteral("Throttle armed"), QStringLiteral("油门已解锁")},
        {QStringLiteral("Throttle disarmed"), QStringLiteral("油门已上锁")},
        {QStringLiteral("Warning: Arming Checks Disabled"), QStringLiteral("警告：飞控起飞前安全检查已关闭！")},
        {QStringLiteral("Radio Failsafe Cleared"), QStringLiteral("遥控器失控保护已解除")},
        {QStringLiteral("GCS Failsafe Cleared"), QStringLiteral("地面站通信失控保护已解除")},
        {QStringLiteral("GPS Glitch or Compass error"), QStringLiteral("定位跳变或磁罗盘异常")},
        {QStringLiteral("Glitch cleared"), QStringLiteral("定位跳变异常已解除")},
        {QStringLiteral("SmartRTL Unavailable, Using Land Mode"), QStringLiteral("智能返航不可用，已改用降落模式")},
        {QStringLiteral("SmartRTL Unavailable, Trying RTL Mode"), QStringLiteral("智能返航不可用，正在尝试常规返航")},
        {QStringLiteral("Trying RTL Mode"), QStringLiteral("正在切换返航模式 (RTL)")},
        {QStringLiteral("Trying Land Mode"), QStringLiteral("正在切换降落模式 (Land)")},
        {QStringLiteral("Calibrating barometer"), QStringLiteral("正在校准气压计…")},
        {QStringLiteral("Baro: no sensors found, skipping calibration"),
         QStringLiteral("气压计：未检测到传感器，跳过校准")},
        {QStringLiteral("Baro: skipping calibration after WDG reset"),
         QStringLiteral("气压计：看门狗复位后跳过校准")},
        {QStringLiteral("Failed to Set Field Elevation: Armed"), QStringLiteral("设置海拔基准失败：飞机已解锁")},
        {QStringLiteral("Stand By Enabled"), QStringLiteral("待机模式已开启")},
        {QStringLiteral("Stand By Disabled"), QStringLiteral("待机模式已关闭")},
        {QStringLiteral("Simple heading reset"), QStringLiteral("简易模式航向基准已重置")},
        {QStringLiteral("Trim saved"), QStringLiteral("姿态微调已保存")},
        {QStringLiteral("AutoTrim not allowed in this mode"), QStringLiteral("当前模式不支持自动配平")},
        {QStringLiteral("AutoTrim running"), QStringLiteral("自动配平正在运行")},
        {QStringLiteral("AutoTrim cancelled"), QStringLiteral("自动配平已取消")},
        {QStringLiteral("VisOdom: reset"), QStringLiteral("外部视觉定位 (VisOdom) 已重置")},
        {QStringLiteral("CrashDump data detected"), QStringLiteral("检测到上次飞控崩溃转储记录")},
        {QStringLiteral("Reboot rejected, ESC cal on reboot"),
         QStringLiteral("重启被拒绝：电调校准已预约在重启时执行")},
        {QStringLiteral("Failed to pause"), QStringLiteral("暂停任务失败")},
        {QStringLiteral("Failed to resume"), QStringLiteral("恢复任务失败")},
        {QStringLiteral("Flight plan received"), QStringLiteral("航线任务已接收")},
        {QStringLiteral("Calibration successful"), QStringLiteral("传感器校准成功")},
        {QStringLiteral("Calibration FAILED"), QStringLiteral("传感器校准失败")},
        {QStringLiteral("Place vehicle level and press any key."), QStringLiteral("请将飞机水平放置后继续")},
        {QStringLiteral("Place vehicle on its LEFT side and press any key."), QStringLiteral("请将飞机左侧朝下放置后继续")},
        {QStringLiteral("Place vehicle on its RIGHT side and press any key."), QStringLiteral("请将飞机右侧朝下放置后继续")},
        {QStringLiteral("Place vehicle nose DOWN and press any key."), QStringLiteral("请将机头朝下放置后继续")},
        {QStringLiteral("Place vehicle nose UP and press any key."), QStringLiteral("请将机头朝上放置后继续")},
        {QStringLiteral("Place vehicle on its BACK and press any key."), QStringLiteral("请将飞机背面朝下（倒扣）放置后继续")},
    };

    if (const auto it = exactMap.constFind(t); it != exactMap.constEnd()) {
        return it.value();
    }

    // -----------------------------------------------------------------------
    // 2. Pattern matches (preserving numbers, units, and key identifiers)
    // -----------------------------------------------------------------------
    QRegularExpressionMatch m;

    // M22 EKF failover dynamic reasons
    static const QRegularExpression reM22EkfSrc2(QStringLiteral("^M22 EKF: LIO2 (.+) -> SRC2 MoCap$"));
    if ((m = reM22EkfSrc2.match(t)).hasMatch()) {
        return QStringLiteral("M22 导航：双雷达定位%1，已无缝切换至 SRC2 动捕").arg(translateLioReason(m.captured(1)));
    }
    static const QRegularExpression reM22EkfNoMocap(QStringLiteral("^M22 EKF: LIO2 (.+), SRC2 MoCap N/A$"));
    if ((m = reM22EkfNoMocap.match(t)).hasMatch()) {
        return QStringLiteral("M22 导航：双雷达定位%1，且动捕不可用").arg(translateLioReason(m.captured(1)));
    }

    // M22 HMIN / Tilt / Contact / ForceCal / CG
    static const QRegularExpression reM22Hmin(QStringLiteral("^M22: (TiltPos|TiltContact) at TTLT_BF_HMIN ([0-9.]+)m$"));
    if ((m = reM22Hmin.match(t)).hasMatch()) {
        return QStringLiteral("M22 保护：%1已到达最低高度限制 %2 m")
            .arg(translateModeName(m.captured(1)), m.captured(2));
    }
    static const QRegularExpression reTiltCompassOfs(QStringLiteral("^Tilt: compass(\\d+) ofs saved, change (.+)$"));
    if ((m = reTiltCompassOfs.match(t)).hasMatch()) {
        return QStringLiteral("M22 变姿：磁罗盘 %1 偏置已保存（变化量 %2）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reContactEngaged(QStringLiteral("^M22 Contact: engaged \\(([+-]?[0-9.]+)N\\)$"));
    if ((m = reContactEngaged.match(t)).hasMatch()) {
        return QStringLiteral("M22 接触：已建立稳定接触（当前力 %1 N）").arg(m.captured(1));
    }
    static const QRegularExpression reContactOverload(QStringLiteral("^M22 Contact: overload ([+-]?[0-9.]+)N! Center stick$"));
    if ((m = reContactOverload.match(t)).hasMatch()) {
        return QStringLiteral("M22 接触：接触力过载（%1 N）！请立即将摇杆回中").arg(m.captured(1));
    }
    static const QRegularExpression reContactApproach(QStringLiteral("^M22 Contact: approach ready \\(Fmax ([+-]?[0-9.]+)N\\)$"));
    if ((m = reContactApproach.match(t)).hasMatch()) {
        return QStringLiteral("M22 接触：接近阶段已就绪（限力 %1 N）").arg(m.captured(1));
    }
    static const QRegularExpression reContactUnloading(QStringLiteral("^M22 Contact: (.+) - unloading$"));
    if ((m = reContactUnloading.match(t)).hasMatch()) {
        QString reason = m.captured(1).trimmed();
        if (reason.contains(QLatin1String("ekf"), Qt::CaseInsensitive)) reason = QStringLiteral("EKF 位姿重置");
        else if (reason.contains(QLatin1String("pos"), Qt::CaseInsensitive)) reason = QStringLiteral("定位丢失");
        else if (reason.contains(QLatin1String("tilt"), Qt::CaseInsensitive)) reason = QStringLiteral("机身倾转变化");
        else if (reason.contains(QLatin1String("sensor"), Qt::CaseInsensitive)) reason = QStringLiteral("力传感器异常");
        else if (reason.contains(QLatin1String("overload"), Qt::CaseInsensitive)) reason = QStringLiteral("接触力过载");
        else if (reason.contains(QLatin1String("mode"), Qt::CaseInsensitive)) reason = QStringLiteral("退出接触模式");
        else if (reason.contains(QLatin1String("disarm"), Qt::CaseInsensitive)) reason = QStringLiteral("准备上锁");
        return QStringLiteral("M22 接触：%1，正在安全卸载接触力").arg(reason);
    }
    static const QRegularExpression reVescLost(QStringLiteral("^VESC: rear ESC (\\d+) STATUS1 lost$"));
    if ((m = reVescLost.match(t)).hasMatch()) {
        return QStringLiteral("尾桨电调故障：VESC %1 通信丢失！").arg(m.captured(1));
    }
    static const QRegularExpression reVescFault(QStringLiteral("^VESC: rear ESC (\\d+) output fault$"));
    if ((m = reVescFault.match(t)).hasMatch()) {
        return QStringLiteral("尾桨电调故障：VESC %1 输出异常！").arg(m.captured(1));
    }
    static const QRegularExpression reVescRestored(QStringLiteral("^VESC: rear ESC (\\d+) restored$"));
    if ((m = reVescRestored.match(t)).hasMatch()) {
        return QStringLiteral("尾桨电调：VESC %1 通信已恢复").arg(m.captured(1));
    }
    static const QRegularExpression reVescCleared(QStringLiteral("^VESC: rear ESC (\\d+) output fault cleared$"));
    if ((m = reVescCleared.match(t)).hasMatch()) {
        return QStringLiteral("尾桨电调：VESC %1 输出异常已清除").arg(m.captured(1));
    }
    static const QRegularExpression reForceHold(QStringLiteral("^M22 ForceCal: hold (.+)$"));
    if ((m = reForceHold.match(t)).hasMatch()) {
        return QStringLiteral("力传感器校准：请摆好%1姿态并扶稳").arg(translateForcePose(m.captured(1)));
    }
    static const QRegularExpression reForceSamp(QStringLiteral("^M22 ForceCal: sampling (.+)\\.\\.\\.$"));
    if ((m = reForceSamp.match(t)).hasMatch()) {
        return QStringLiteral("力传感器校准：正在采样%1…").arg(translateForcePose(m.captured(1)));
    }
    static const QRegularExpression reForceNoisy(QStringLiteral("^M22 ForceCal: noisy \\(([0-9.]+)N\\), keep tip clear$"));
    if ((m = reForceNoisy.match(t)).hasMatch()) {
        return QStringLiteral("力传感器校准：读数噪声过大（%1 N），请确保接触头悬空不碰物").arg(m.captured(1));
    }
    static const QRegularExpression reForceBadRange(QStringLiteral("^M22 ForceCal: bad range m=([+-]?[0-9.]+) bz=([+-]?[0-9.]+)$"));
    if ((m = reForceBadRange.match(t)).hasMatch()) {
        return QStringLiteral("力传感器校准：解算参数超限（质量=%1 kg，横向补偿=%2）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reForceOk(QStringLiteral("^M22 ForceCal: OK ofs=([+-]?[0-9.]+) m=([+-]?[0-9.]+) bz=([+-]?[0-9.]+)$"));
    if ((m = reForceOk.match(t)).hasMatch()) {
        return QStringLiteral("力传感器校准：成功（零偏=%1 N，质量=%2 kg，横向补偿=%3）")
            .arg(m.captured(1), m.captured(2), m.captured(3));
    }
    static const QRegularExpression reCgRes(QStringLiteral("^M22 CG: X=([+-]?[0-9.]+)mm Y=([+-]?[0-9.]+)mm \\(spr ([0-9.]+)mm\\)$"));
    if ((m = reCgRes.match(t)).hasMatch()) {
        return QStringLiteral("M22 重心估计：X=%1 mm，Y=%2 mm（离散度 %3 mm）")
            .arg(m.captured(1), m.captured(2), m.captured(3));
    }
    static const QRegularExpression reCgSet(QStringLiteral("^M22 CG: after disarm set MOT_CG_X=([+-]?[0-9.]+)$"));
    if ((m = reCgSet.match(t)).hasMatch()) {
        return QStringLiteral("M22 重心估计：上锁后建议设置 MOT_CG_X=%1").arg(m.captured(1));
    }
    static const QRegularExpression reCgOor(QStringLiteral("^M22 CG: out of range X=([+-]?[0-9.]+)mm Y=([+-]?[0-9.]+)mm$"));
    if ((m = reCgOor.match(t)).hasMatch()) {
        return QStringLiteral("M22 重心估计：结果超出有效范围（X=%1 mm，Y=%2 mm）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reCgUnstable(QStringLiteral("^M22 CG: unstable spr=([0-9.]+)mm drf=([0-9.]+)mm$"));
    if ((m = reCgUnstable.match(t)).hasMatch()) {
        return QStringLiteral("M22 重心估计：悬停不稳定（离散度 %1 mm，漂移 %2 mm）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reCgRejForce(QStringLiteral("^M22 CG: rejected \\(force ([+-]?[0-9.]+)N\\)$"));
    if ((m = reCgRejForce.match(t)).hasMatch()) {
        return QStringLiteral("M22 重心估计：已拒绝（检测到外力 %1 N，请保持空载）").arg(m.captured(1));
    }
    static const QRegularExpression reCgAborted(QStringLiteral("^M22 CG: aborted \\((.+)\\)$"));
    if ((m = reCgAborted.match(t)).hasMatch()) {
        QString reason = m.captured(1).trimmed();
        if (reason.contains(QLatin1String("switch"), Qt::CaseInsensitive)) reason = QStringLiteral("开关已关闭");
        else if (reason.contains(QLatin1String("mode"), Qt::CaseInsensitive)) reason = QStringLiteral("飞行模式已切换");
        else if (reason.contains(QLatin1String("disarm"), Qt::CaseInsensitive)) reason = QStringLiteral("飞机已上锁");
        else if (reason.contains(QLatin1String("not flying"), Qt::CaseInsensitive)) reason = QStringLiteral("飞机未在空中");
        else if (reason.contains(QLatin1String("tilt"), Qt::CaseInsensitive)) reason = QStringLiteral("存在倾转偏置角");
        else if (reason.contains(QLatin1String("stick"), Qt::CaseInsensitive)) reason = QStringLiteral("检测到摇杆操作");
        else if (reason.contains(QLatin1String("force"), Qt::CaseInsensitive)) reason = QStringLiteral("检测到外部接触力");
        else if (reason.contains(QLatin1String("timeout"), Qt::CaseInsensitive)) reason = QStringLiteral("采样超时");
        return QStringLiteral("M22 重心估计：已中止（%1）").arg(reason);
    }

    // RK3588S / LIO / LidarCal / Map dynamic messages
    static const QRegularExpression reLioCalLoaded(QStringLiteral("^M22 LIO: Calibration v(\\d+) loaded$"));
    if ((m = reLioCalLoaded.match(t)).hasMatch()) {
        return QStringLiteral("激光定位：新外参 V%1 已加载确认").arg(m.captured(1));
    }
    static const QRegularExpression reMapSaved(QStringLiteral("^M22 Map: Saved ([0-9.]+k?) pts \\((\\d+)mm\\)$"));
    if ((m = reMapSaved.match(t)).hasMatch()) {
        return QStringLiteral("M22 建图：已保存点云地图 %1 点（体素 %2 mm）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reLcalTiltLevel(QStringLiteral("^M22 LidarCal: Tilt (\\d+)deg>15, place level$"));
    if ((m = reLcalTiltLevel.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：当前倾角 %1° > 15°，请水平放平机身").arg(m.captured(1));
    }
    static const QRegularExpression reLcalTilt4(QStringLiteral("^M22 LidarCal: Tilt (\\d+)deg, need 15-65deg$"));
    if ((m = reLcalTilt4.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：当前倾角 %1°，第 4 步需垫高倾斜 15°–65°").arg(m.captured(1));
    }
    static const QRegularExpression reLcalTiltInv(QStringLiteral("^M22 LidarCal: Tilt (\\d+)deg invalid, retry$"));
    if ((m = reLcalTiltInv.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：倾角 %1° 无效，请调整后重试").arg(m.captured(1));
    }
    static const QRegularExpression reLcalSamp(QStringLiteral("^M22 LidarCal: Sampling pose (\\d+)(?: \\(5s\\)\\.\\.\\.)?$"));
    if ((m = reLcalSamp.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：正在采样姿态 %1（5 秒），请勿移动机身…").arg(m.captured(1));
    }
    static const QRegularExpression reLcalFewPts(QStringLiteral("^M22 LidarCal: Pose (\\d+) too few pts, retry$"));
    if ((m = reLcalFewPts.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：姿态 %1 有效点云过少，请重试").arg(m.captured(1));
    }
    static const QRegularExpression reLcalYaw(QStringLiteral("^M22 LidarCal: Yaw diff (\\d+)deg<25(?:, rotate more)?$"));
    if ((m = reLcalYaw.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：航向转动仅 %1°（需 ≥25°），请多转一些").arg(m.captured(1));
    }
    static const QRegularExpression reLcalPoseOkPts(QStringLiteral("^M22 LidarCal: Pose (\\d+) OK \\(([^)]+)\\)$"));
    if ((m = reLcalPoseOkPts.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：姿态 %1 采样完成（%2）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reLcalPoseOk(QStringLiteral("^M22 LidarCal: Pose (\\d+) OK$"));
    if ((m = reLcalPoseOk.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：姿态 %1 采样完成").arg(m.captured(1));
    }
    static const QRegularExpression reLcalPoseReady(QStringLiteral("^M22 LidarCal: Pose (\\d+) ready$"));
    if ((m = reLcalPoseReady.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：姿态 %1 已就绪，请点击确认").arg(m.captured(1));
    }
    static const QRegularExpression reLcalPoseLost(QStringLiteral("^M22 LidarCal: Pose (\\d+) LiDAR/PTP lost, retry$"));
    if ((m = reLcalPoseLost.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：姿态 %1 雷达或 PTP 断流，请重试").arg(m.captured(1));
    }
    static const QRegularExpression reLcalShaken(QStringLiteral("^M22 LidarCal: Shaken, retrying pose (\\d+)$"));
    if ((m = reLcalShaken.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：检测到机身晃动，正在重新采样姿态 %1").arg(m.captured(1));
    }
    static const QRegularExpression reLcalOkVer(
        QStringLiteral("^M22 LidarCal: OK v(\\d+) ([0-9.]+)->([0-9.]+) side ([0-9.]+)->([0-9.]+)mm$"));
    if ((m = reLcalOkVer.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：通过！新外参 V%1（总体残差 %2→%3 mm，侧墙 %4→%5 mm）")
            .arg(m.captured(1), m.captured(2), m.captured(3), m.captured(4), m.captured(5));
    }
    static const QRegularExpression reLcalOk(
        QStringLiteral("^M22 LidarCal: OK ([0-9.]+)->([0-9.]+) side ([0-9.]+)->([0-9.]+)mm$"));
    if ((m = reLcalOk.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：通过！（总体残差 %1→%2 mm，侧墙 %3→%4 mm）")
            .arg(m.captured(1), m.captured(2), m.captured(3), m.captured(4));
    }
    static const QRegularExpression reLcalFailGate(QStringLiteral("^M22 LidarCal: FAIL(?: gate:)? (.+)$"));
    if ((m = reLcalFailGate.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：未通过质量门禁（%1）").arg(translateLidarCalGateReasons(m.captured(1)));
    }
    static const QRegularExpression reLcalSolveErr(QStringLiteral("^M22 LidarCal: Solve error: (.+)$"));
    if ((m = reLcalSolveErr.match(t)).hasMatch()) {
        return QStringLiteral("双雷达校准：外参解算异常（%1）").arg(m.captured(1));
    }

    // ArduPilot EKF Failsafe & EKF3 lifecycle
    static const QRegularExpression reEkfFsMode(QStringLiteral("^EKF Failsafe: changed to (.+) Mode$"));
    if ((m = reEkfFsMode.match(t)).hasMatch()) {
        return QStringLiteral("EKF 定位保护：已自动切换至%1").arg(translateModeName(m.captured(1)));
    }
    static const QRegularExpression reEkfVar(QStringLiteral("^EKF variance: (.+)$"));
    if ((m = reEkfVar.match(t)).hasMatch()) {
        return QStringLiteral("EKF 定位方差异常：%1").arg(m.captured(1));
    }
    static const QRegularExpression reEkfPrimary(QStringLiteral("^EKF primary changed:(\\d+)$"));
    if ((m = reEkfPrimary.match(t)).hasMatch()) {
        return QStringLiteral("EKF 主核心已切换至 Core %1").arg(m.captured(1));
    }
    static const QRegularExpression reEkf3Lane(QStringLiteral("^EKF3 lane switch (\\d+)$"));
    if ((m = reEkf3Lane.match(t)).hasMatch()) {
        return QStringLiteral("EKF3 主核心已切换至 IMU%1").arg(m.captured(1));
    }
    static const QRegularExpression reEkf3Imu(QStringLiteral("^EKF3 IMU(\\d+) (.+)$"));
    if ((m = reEkf3Imu.match(t)).hasMatch()) {
        const QString idx = m.captured(1);
        const QString rest = m.captured(2);
        if (rest == QLatin1String("initialised")) return QStringLiteral("EKF3 通道 %1 已初始化").arg(idx);
        if (rest == QLatin1String("tilt alignment complete")) return QStringLiteral("EKF3 通道 %1 水平姿态对齐完成").arg(idx);
        if (rest == QLatin1String("yaw aligned")) return QStringLiteral("EKF3 通道 %1 航向对齐完成").arg(idx);
        if (rest == QLatin1String("yaw external")) return QStringLiteral("EKF3 通道 %1 已启用外部航向").arg(idx);
        if (rest == QLatin1String("yaw fallback active")) return QStringLiteral("EKF3 通道 %1 航向已切入备用源").arg(idx);
        if (rest == QLatin1String("emergency yaw reset")) return QStringLiteral("EKF3 通道 %1 触发紧急航向重置！").arg(idx);
        if (rest == QLatin1String("is using LIO2 data")) return QStringLiteral("EKF3 通道 %1 正在融合双雷达 LIO2 数据").arg(idx);
        if (rest == QLatin1String("is using external nav data")) return QStringLiteral("EKF3 通道 %1 正在融合外部导航数据").arg(idx);
        if (rest == QLatin1String("is using GPS")) return QStringLiteral("EKF3 通道 %1 正在融合 GPS 数据").arg(idx);
        if (rest == QLatin1String("fusing odometry")) return QStringLiteral("EKF3 通道 %1 正在融合里程计数据").arg(idx);
        if (rest == QLatin1String("fusing optical flow")) return QStringLiteral("EKF3 通道 %1 正在融合光流数据").arg(idx);
        if (rest == QLatin1String("origin set")) return QStringLiteral("EKF3 通道 %1 局部原点已设置").arg(idx);
        if (rest == QLatin1String("stopped aiding")) return QStringLiteral("EKF3 通道 %1 已停止外部位置融合").arg(idx);
        if (rest == QLatin1String("started relative aiding")) return QStringLiteral("EKF3 通道 %1 已启动相对位置融合").arg(idx);
        if (rest == QLatin1String("forced reset")) return QStringLiteral("EKF3 通道 %1 已强制重置").arg(idx);
        if (rest == QLatin1String("yaw aligned to GPS velocity")) return QStringLiteral("EKF3 通道 %1 已按 GPS 速度对齐航向").arg(idx);
        if (rest == QLatin1String("yaw aligned using GPS")) return QStringLiteral("EKF3 通道 %1 已通过 GPS 对齐航向").arg(idx);

        QRegularExpressionMatch sm;
        static const QRegularExpression reInitPos(QStringLiteral("^initial pos NED = ([^ ]+) \\(m\\)$"));
        if ((sm = reInitPos.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 初始位置 NED = %2 m").arg(idx, sm.captured(1));
        }
        static const QRegularExpression reInitVel(QStringLiteral("^initial vel NED = ([^ ]+) \\(m/s\\)$"));
        if ((sm = reInitVel.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 初始速度 NED = %2 m/s").arg(idx, sm.captured(1));
        }
        static const QRegularExpression reMagInit(QStringLiteral("^MAG(\\d+) initial yaw alignment complete$"));
        if ((sm = reMagInit.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 磁罗盘 %2 初始航向对齐完成").arg(idx, sm.captured(1));
        }
        static const QRegularExpression reMagFlight(QStringLiteral("^MAG(\\d+) in-flight yaw alignment complete$"));
        if ((sm = reMagFlight.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 磁罗盘 %2 空中航向对齐完成").arg(idx, sm.captured(1));
        }
        static const QRegularExpression reMagAnom(QStringLiteral("^MAG(\\d+) ground mag anomaly, yaw re-aligned$"));
        if ((sm = reMagAnom.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 磁罗盘 %2 地面磁场异常，已重对齐航向").arg(idx, sm.captured(1));
        }
        static const QRegularExpression reSwitchCompass(QStringLiteral("^switching to compass (\\d+)$"));
        if ((sm = reSwitchCompass.match(rest)).hasMatch()) {
            return QStringLiteral("EKF3 通道 %1 切换至磁罗盘 %2").arg(idx, sm.captured(1));
        }
    }

    static const QRegularExpression reSrcSet(QStringLiteral("^Using EKF Source Set (\\d+)$"));
    if ((m = reSrcSet.match(t)).hasMatch()) {
        return QStringLiteral("飞控已切换至 EKF 融合源组 SRC%1").arg(m.captured(1));
    }

    // Mode change failure
    static const QRegularExpression reModeFail(QStringLiteral("^Mode change to (.+) failed: (.+)$"));
    if ((m = reModeFail.match(t)).hasMatch()) {
        const QString modeZh = translateModeName(m.captured(1));
        QString reason = m.captured(2).trimmed();
        if (reason == QLatin1String("requires position")) {
            reason = QStringLiteral("需要有效位置估计");
        } else if (reason == QLatin1String("EKF not healthy")) {
            reason = QStringLiteral("EKF 定位状态异常");
        } else if (reason == QLatin1String("not armed")) {
            reason = QStringLiteral("飞机尚未解锁");
        } else if (reason == QLatin1String("no mission")) {
            reason = QStringLiteral("缺少有效航线任务");
        } else if (reason == QLatin1String("SmartRTL not available")) {
            reason = QStringLiteral("智能返航不可用");
        } else {
            reason = translate(reason);
        }
        return QStringLiteral("切换至%1失败：%2").arg(modeZh, reason);
    }

    // Generic Failsafe (Radio / GCS / Battery / Terrain / DeadReckon)
    static const QRegularExpression reFsAction(QStringLiteral("^(\\w+) Failsafe - (.+)$"));
    if ((m = reFsAction.match(t)).hasMatch()) {
        return QStringLiteral("%1失控保护触发：%2")
            .arg(translateFailsafeType(m.captured(1)), translateFailsafeAction(m.captured(2)));
    }
    static const QRegularExpression reFsOnly(QStringLiteral("^(\\w+) Failsafe$"));
    if ((m = reFsOnly.match(t)).hasMatch()) {
        return QStringLiteral("%1失控保护已触发！").arg(translateFailsafeType(m.captured(1)));
    }

    // Crash / Thrust loss / Yaw imbalance
    static const QRegularExpression reCrash(QStringLiteral("^Crash: Disarming(.*)$"));
    if ((m = reCrash.match(t)).hasMatch()) {
        const QString extra = m.captured(1).trimmed();
        return extra.isEmpty() ? QStringLiteral("检测到坠机/剧烈撞击，已紧急上锁！")
                               : QStringLiteral("检测到坠机/剧烈撞击，已紧急上锁！（%1）").arg(extra);
    }
    static const QRegularExpression reThrustLoss(QStringLiteral("^Potential Thrust Loss \\((\\d+)\\)$"));
    if ((m = reThrustLoss.match(t)).hasMatch()) {
        return QStringLiteral("严重警告：电机 %1 疑似推力损失！").arg(m.captured(1));
    }
    static const QRegularExpression reYawImb(QStringLiteral("^Yaw Imbalance (\\d+)%$"));
    if ((m = reYawImb.match(t)).hasMatch()) {
        return QStringLiteral("严重警告：航向力矩严重失衡（%1%）！").arg(m.captured(1));
    }

    // SmartRTL / Baro / Field elevation / Frame / IMU / RC aux switches
    static const QRegularExpression reSmartRtl(QStringLiteral("^SmartRTL deactivated: (.+)$"));
    if ((m = reSmartRtl.match(t)).hasMatch()) {
        QString reason = m.captured(1).trimmed();
        if (reason == QLatin1String("bad position")) reason = QStringLiteral("缺少有效位置估计");
        else if (reason == QLatin1String("buffer full")) reason = QStringLiteral("返航轨迹缓存已满");
        return QStringLiteral("智能返航 (SmartRTL) 已停用：%1").arg(reason);
    }
    static const QRegularExpression reBaroCal(QStringLiteral("^Barometer (\\d+) calibration complete$"));
    if ((m = reBaroCal.match(t)).hasMatch()) {
        return QStringLiteral("气压计 %1 校准完成").arg(m.captured(1));
    }
    static const QRegularExpression reFieldElev(QStringLiteral("^Field Elevation Set: ([+-]?[0-9.]+)m$"));
    if ((m = reFieldElev.match(t)).hasMatch()) {
        return QStringLiteral("起飞场海拔基准已设为 %1 m").arg(m.captured(1));
    }
    static const QRegularExpression reFrame(QStringLiteral("^Frame: (.+)$"));
    if ((m = reFrame.match(t)).hasMatch()) {
        return QStringLiteral("机架类型：%1").arg(m.captured(1));
    }
    static const QRegularExpression reImuHiRes(QStringLiteral("^IMU(\\d+): fast hi-res sampling (.+)$"));
    if ((m = reImuHiRes.match(t)).hasMatch()) {
        return QStringLiteral("IMU%1：高速高分辨率采样已就绪（%2）").arg(m.captured(1), m.captured(2));
    }
    static const QRegularExpression reRcTriTilt(QStringLiteral("^RC(\\d+): TriTilt (.+) (HIGH|MIDDLE|LOW)$"));
    if ((m = reRcTriTilt.match(t)).hasMatch()) {
        QString fn = m.captured(2).trimmed();
        if (fn == QLatin1String("Pitch Control")) fn = QStringLiteral("变姿控制");
        else if (fn == QLatin1String("Return To Zero")) fn = QStringLiteral("一键回零");
        else if (fn == QLatin1String("6DoF Translation")) fn = QStringLiteral("六自由度平移");
        else if (fn == QLatin1String("CG Estimate")) fn = QStringLiteral("重心在线估计");
        return QStringLiteral("通道 RC%1：M22 %2 切至%3")
            .arg(m.captured(1), fn, translateAuxPos(m.captured(3)));
    }
    static const QRegularExpression reRcAux(QStringLiteral("^RC(\\d+): (.+) (HIGH|MIDDLE|LOW)$"));
    if ((m = reRcAux.match(t)).hasMatch()) {
        return QStringLiteral("通道 RC%1：%2 切至%3")
            .arg(m.captured(1), m.captured(2).trimmed(), translateAuxPos(m.captured(3)));
    }
    static const QRegularExpression reReachedCmd(QStringLiteral("^Reached command #(\\d+)$"));
    if ((m = reReachedCmd.match(t)).hasMatch()) {
        return QStringLiteral("已到达航点 #%1").arg(m.captured(1));
    }

    // Fallback: return original unmodified so no information is ever lost
    return raw;
}

}  // namespace M22StatusTextZh
