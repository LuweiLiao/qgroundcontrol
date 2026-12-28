#pragma once

#include <QtCore/QString>

namespace M22StatusTextZh {

/// Translate ArduPilot / RK3588S / M22 MAVLink STATUSTEXT messages into natural Chinese
/// for ground-station display (critical popups, PreArm banner, Messages list, M22 drawers).
/// Raw English text is preserved on Vehicle::textMessageReceived so internal QGC parsers
/// (sensor calibration, M22 calibration state machines, etc.) remain 100% unaffected.
/// Already-Chinese messages and unrecognized messages are returned unchanged.
QString translate(const QString& raw);

/// Returns true if the message (raw or translated) represents a PreArm check message,
/// used to prevent duplicate critical-popup alerts alongside the PreArm map banner.
bool isPreArmMessage(const QString& text);

}  // namespace M22StatusTextZh
