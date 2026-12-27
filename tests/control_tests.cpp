#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include "imu/AttitudeEstimator.h"
#include "imu/ExamenProtocol.hpp"
#include "imu/ImuConfig.hpp"
#include "algorithm/LQI/lqi_controller.h"
#include "algorithm/PID/pid.h"
#include "chassis/chassis_control.h"
#include "chassis/chassis_follow.h"
#include "chassis/feeder_control.h"
#include "shoot/feeder_request.h"
#include "shoot/shoot_control.h"
#include "gimbal/yaw_control.h"
#include "gimbal/platform_pitch.h"
#include "gimbal/AimPitchSysId.hpp"
#include "gimbal/YawSineSysId.hpp"
#include "motor/target.h"
#include "remote_command.h"
#include "communication/encoder_telemetry.h"
#include "communication/interboard_wire.h"
#include "rc/FSi6x.hpp"

namespace
{
    void Check(bool condition, const char* message)
    {
        if (!condition) { std::fprintf(stderr, "%s\n", message); std::exit(1); }
    }
    void Near(float actual, float expected, float tolerance, const char* message)
    {
        if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
        {
            std::fprintf(stderr, "%s: actual=%g expected=%g tolerance=%g\n", message,
                         static_cast<double>(actual), static_cast<double>(expected), static_cast<double>(tolerance));
            std::exit(1);
        }
    }
    constexpr float kGravity = 9.79140F;

    void Examen()
    {
        using imu::examen::Command;
        using imu::examen::EulerFrame;
        static_assert(Command(0x90U, std::array<std::uint8_t, 4>{0xA2U, 0x80U, 0x0CU, 0x01U}).back() == 0x8CU);
        static_assert(Command(0x91U, std::array<std::uint8_t, 1>{0x02U}).back() == 0xB8U);

        imu::examen::EulerParser parser;
        EulerFrame euler{};
        const auto consume = [&parser, &euler](const auto& bytes)
        {
            int received = 0;
            for (auto byte : bytes)
                received += parser.Push(byte, euler) ? 1 : 0;
            return received;
        };

        const auto frame = Command(0xA3U, std::array<std::uint8_t, 6>{0x02U, 0, 0x2EU, 0xFBU, 0x05U, 0});
        Check(!parser.Push(0x36U, euler), "Partial header does not publish Euler");
        for (std::size_t i = 0; i < frame.size() - 1; ++i)
            Check(!parser.Push(frame[i], euler), "A3 is incomplete before CRC byte");
        Check(parser.Push(frame.back(), euler), "A3 completes across chunks and repeated frame-head byte");
        Near(euler.roll_deg, 0.02F, 0.001F, "A3 roll is signed little-endian centidegrees");
        Near(euler.pitch_deg, -12.34F, 0.001F, "A3 pitch is signed little-endian centidegrees");
        Near(euler.yaw_deg, 0.05F, 0.001F, "A3 yaw is signed little-endian centidegrees");

        auto corrupted = frame;
        corrupted.back() ^= 0x01U;
        Check(consume(corrupted) == 0, "Bad CRC is discarded");
        Check(consume(Command(0xA3U, std::array<std::uint8_t, 6>{0, 0, 0x29U, 0x23U, 0, 0})) == 0,
              "A3 pitch outside +/-90 degrees is rejected");
        Check(consume(Command(0xA3U, std::array<std::uint8_t, 6>{0, 0, 0, 0, 0x51U, 0x46U})) == 0,
              "A3 yaw outside +/-180 degrees is rejected");
        Check(consume(Command(0xA2U, std::array<std::uint8_t, 12>{})) == 0, "Other frame types do not update Euler");
        for (std::size_t i = 0; i < frame.size() - 2; ++i)
            Check(!parser.Push(frame[i], euler), "Truncated frame is not published");
        Check(consume(frame) == 1, "Parser recovers on the next frame after a truncation");
        Check(consume(frame) == 1, "Consecutive A3 frames each publish once");

        imu::examen::AngularRateFrame angularRate{};
        const auto gyro = Command(0xA2U, std::array<std::uint8_t, 12>{
            0xD2U, 0x04U, 0, 0, 0x2EU, 0xFBU, 0xFFU, 0xFFU, 0xE8U, 0x03U, 0, 0});
        for (auto byte : gyro)
            Check(!parser.Push(byte, euler, &angularRate), "A2 does not publish Euler");
        Check(angularRate.valid, "A2 with valid CRC publishes angular rate");
        Near(angularRate.body_dps[0], 1.234F, 0.001F, "A2 X uses 0.001 dps per count");
        Near(angularRate.body_dps[1], -1.234F, 0.001F, "A2 Y is signed little-endian int32");
        Near(angularRate.body_dps[2], 1.0F, 0.001F, "A2 Z is the last four payload bytes");
        angularRate = {};
        auto badGyro = gyro;
        badGyro.back() ^= 1U;
        for (auto byte : badGyro)
            parser.Push(byte, euler, &angularRate);
        Check(!angularRate.valid, "A2 with bad CRC does not publish angular rate");

        imu::examen::HeadingTracker tracker;
        auto heading = tracker.Update(179.0F, 0.005F);
        Near(heading.heading_deg, 179.0F, 0.001F, "Yaw tracker starts from absolute yaw");
        Near(heading.rate_dps, 0.0F, 0.001F, "First yaw sample has no rate");
        heading = tracker.Update(-179.0F, 0.005F);
        Near(heading.heading_deg, 181.0F, 0.001F, "Yaw tracker unwraps +/-180 crossing");
        Near(heading.rate_dps, 400.0F, 0.01F, "Yaw rate uses the configured sample period");
        const auto epochBeforeJump = heading.reference_epoch;
        heading = tracker.Update(80.0F, 0.005F);
        Near(heading.heading_deg, 80.0F, 0.001F, "Large yaw jump re-anchors the heading");
        Near(heading.rate_dps, 0.0F, 0.001F, "Large yaw jump suppresses the rate");
        Check(heading.reference_epoch != epochBeforeJump, "Large yaw jump increments the reference epoch");
    }

    void PlatformPitch()
    {
        using gimbal::FoldCommand;
        using gimbal::PitchGravityNm;
        const float horizontal = PitchGravityNm(-0.33F, 0, true, 0);
        Near(horizontal, -0.33F, 0.0001F, "Signed horizontal holding torque");
        for (float angle : {-60.0F, 60.0F})
            Near(PitchGravityNm(-0.33F, 2, true, angle + 2), -0.165F, 0.0001F, "Gravity with level offset");
        Near(PitchGravityNm(-0.33F, 0, false, 0), 0, 0, "Stale IMU disables gravity only");
        Near(PitchGravityNm(-0.33F, 0, true, 85), 0, 0, "Reject extreme tilt");
        Near(PitchGravityNm(-0.33F, 0, true, NAN), 0, 0, "Reject invalid tilt");
        Near(PitchGravityNm(0, 0, true, 0), 0, 0, "Gravity can be disabled");
        Near(PitchGravityNm(-0.60F, 0.0F, true, 30.0F, 0.36F), -0.60F * std::cos(0.5235987756F) + 0.18F,
             0.001F, "Two-term gravity model adds shifted COM sine term");
        LQI_Init_Config_s cfg{};
        cfg.k_angle = 1;
        cfg.sample_period_s = 0.001F;
        cfg.output_min_a = -3;
        cfg.output_max_a = 3;
        LQIController pitch;
        Check(pitch.Configure(cfg), "Configure pitch LQI");
        Near(pitch.Update(0, 0, 0, 0.001F, horizontal), horizontal, 0.0001F, "Hold with gravity");
        Near(pitch.Update(-3, 0, 0, 0.001F, horizontal), -3, 0.0001F, "Limit combined torque");
        Near(pitch.Update(1, 0, 0, 0.001F, PitchGravityNm(-0.33F, 0, false, 0)), 1, 0.0001F,
             "Encoder control remains active without IMU");

        gimbal::PitchPresetHandoff handoff;
        handoff.Select(FoldCommand::Unfold, false);
        handoff.Update(true, false);
        Check(!handoff.LevelAtEndpoint(), "Aim pitch arriving alone does not start leveling");
        handoff.Update(false, true);
        Check(!handoff.LevelAtEndpoint(), "Folding pitch arriving alone does not start leveling");
        handoff.Update(true, true);
        Check(handoff.LevelAtEndpoint(), "Both axes at the preset start leveling");
        handoff.Select(FoldCommand::Unfold, true);
        Check(!handoff.ManualAim(), "Stick input waits for initial leveling");
        handoff.Update(true, true);
        handoff.Select(FoldCommand::Unfold, false);
        Check(handoff.LevelAtEndpoint(), "Centered stick after unfolding keeps leveling");
        handoff.Select(FoldCommand::Unfold, true);
        Check(handoff.ManualAim() && !handoff.LevelAtEndpoint(), "Stick movement takes over after leveling");
        handoff.Update(false, true);
        handoff.Select(FoldCommand::Unfold, false);
        Check(handoff.ManualAim(), "Releasing the stick keeps manual position hold");
        handoff.Select(FoldCommand::Fold, true);
        Check(!handoff.ManualAim() && !handoff.LevelAtEndpoint(), "Folding starts a fresh preset");
        handoff.Update(true, true);
        handoff.Update(true, true);
        handoff.Select(FoldCommand::Fold, true);
        Check(handoff.LevelAtEndpoint() && !handoff.ManualAim(), "Folded pitch stays level with the stick held");
        handoff.Select(FoldCommand::Unfold, false);
        Check(!handoff.LevelAtEndpoint(), "The next unfold must settle both axes again");

        constexpr uint16_t folded = 2170U;
        constexpr uint16_t unfolded = 3083U;
        constexpr uint16_t midpoint = gimbal::DecreasingPitchArcMidpoint(folded, unfolded);
        for (const float direction : {1.0F, -1.0F})
        {
            const float scale = direction * gimbal::kPitchCountToDeg;
            const float foldedDeg = (folded + 0.5F) * scale;
            const float reference = gimbal::PitchArcReferenceDeg(midpoint, folded, foldedDeg, scale);
            const float unfoldedDeg = gimbal::PitchArcTargetDeg(midpoint, unfolded, reference, scale);
            Near(unfoldedDeg - foldedDeg, -7279.0F * scale, 0.001F, "Unfold follows the decreasing arc across encoder zero");
            const float wrappedDeg = -0.5F * scale;
            Near(gimbal::PitchArcReferenceDeg(midpoint, 8191U, wrappedDeg, scale), reference, 0.001F,
                 "The selected arc survives the zero crossing");
            const float reverseReference = gimbal::PitchArcReferenceDeg(midpoint, unfolded, unfoldedDeg, scale);
            Near(gimbal::PitchArcTargetDeg(midpoint, folded, reverseReference, scale), foldedDeg, 0.001F,
                 "Fold returns through the same arc to the original encoder turn");

            // ResolvePitchArcReferenceDeg disambiguates 360 deg turns across the raw=2627 jump cut.
            constexpr float kGear = 3.974F;
            const int motorToPitchSign = direction > 0.0F ? +1 : -1;
            const float signedGear = static_cast<float>(motorToPitchSign) * kGear;
            // 1) Unfolded and manually aimed to -25 deg IMU (crosses raw=2627 cut by ~20 deg IMU).
            const float pitchedDownDeg = unfoldedDeg - 25.0F * signedGear;
            const uint16_t pitchedDownRaw = static_cast<uint16_t>(
                (static_cast<int>(unfolded) - static_cast<int>(std::lround(25.0F * kGear / gimbal::kPitchCountToDeg)) +
                 8192) % 8192);
            const float resolvedDownRef = gimbal::ResolvePitchArcReferenceDeg(
                folded, unfolded, pitchedDownRaw, pitchedDownDeg, scale,
                false, true, true, -25.0F, 0.0F, motorToPitchSign, kGear);
            Near(resolvedDownRef, reference, 0.001F,
                 "Unfolded pitch-down across raw=2627 jump cut keeps the exact same preset turn");
            Near(gimbal::PitchArcTargetDeg(midpoint, folded, resolvedDownRef, scale), foldedDeg, 0.001F,
                 "Fold from -25 deg IMU unfolded aims for the true folded turn, not -360 deg");

            // 2) Unfolded and manually aimed to +28 deg IMU.
            const float pitchedUpDeg = unfoldedDeg + 28.0F * signedGear;
            const uint16_t pitchedUpRaw = static_cast<uint16_t>(
                (static_cast<int>(unfolded) + static_cast<int>(std::lround(28.0F * kGear / gimbal::kPitchCountToDeg))) %
                8192);
            Near(gimbal::ResolvePitchArcReferenceDeg(
                     folded, unfolded, pitchedUpRaw, pitchedUpDeg, scale,
                     false, true, true, +28.0F, 0.0F, motorToPitchSign, kGear),
                 reference, 0.001F,
                 "Unfolded pitch-up at +28 deg IMU keeps the exact same preset turn");

            // 3) Folded endpoint slightly overshot past raw=2627 to raw=2800 (+630 counts = +27.7 deg).
            const float foldedOvershootDeg = foldedDeg + 630.0F * scale;
            const float resolvedFoldedRef = gimbal::ResolvePitchArcReferenceDeg(
                folded, unfolded, 2800U, foldedOvershootDeg, scale,
                true, false, false, 0.0F, 0.0F, motorToPitchSign, kGear);
            Near(resolvedFoldedRef, reference, 0.001F,
                 "Folded endpoint overshot past raw=2627 still snaps to the exact same preset turn");
            Near(gimbal::PitchArcTargetDeg(midpoint, unfolded, resolvedFoldedRef, scale), unfoldedDeg, 0.001F,
                 "Unfold from overshot folded pose aims for the true unfolded turn, not +360 deg");

            // 4) Fallback without endpoint proximity matches PitchArcReferenceDeg.
            Near(gimbal::ResolvePitchArcReferenceDeg(
                     folded, unfolded, unfolded, unfoldedDeg, scale,
                     false, false, false, 0.0F, 0.0F, motorToPitchSign, kGear),
                 reverseReference, 0.001F,
                 "ResolvePitchArcReferenceDeg falls back to PitchArcReferenceDeg when endpoint side is unknown");

            // 5) Real 1:1 single-turn PMAX=pi endpoints (folded=4580, unfolded=2760, ~80.0 deg arc crossing 4096).
            constexpr uint16_t realFolded = 4580U;
            constexpr uint16_t realUnfolded = 2760U;
            constexpr uint16_t realMidpoint = gimbal::DecreasingPitchArcMidpoint(realFolded, realUnfolded);
            const float realUnfoldedDeg = (realUnfolded + 0.5F) * scale;
            const float realRef = gimbal::ResolvePitchArcReferenceDeg(
                realFolded, realUnfolded, realUnfolded, realUnfoldedDeg, scale,
                false, true, true, 0.0F, 0.0F, motorToPitchSign, 1.0F);
            const float realFoldedDeg = gimbal::PitchArcTargetDeg(realMidpoint, realFolded, realRef, scale);
            Near(realFoldedDeg - realUnfoldedDeg, 1820.0F * scale, 0.001F,
                 "Real 1:1 fold arc advances +80.0 deg across 4096 (+/-pi)");
        }

        gimbal::PlatformPitchTarget target;
        const auto update = [&target](FoldCommand command, float pitch, float stick = 0.0F)
        {
            target.Update(command, pitch, stick, 100.0F, 0.01F);
            return target.Error(pitch);
        };

        Near(update(FoldCommand::Neutral, 8.0F, 1.0F), 1.0F, 0.001F, "Manual stick changes the world target");
        Near(update(FoldCommand::Fold, 10.0F, -1.0F), 0.0F, 0.001F, "Fold starts by latching measured pitch");
        Near(update(FoldCommand::Fold, 11.0F, -1.0F), -1.0F, 0.001F, "A held fold switch and stick do not reset the reference");
        Near(update(FoldCommand::Neutral, 9.0F), 1.0F, 0.001F, "Pausing in neutral retains the reference");
        Near(update(FoldCommand::Unfold, 12.0F), -2.0F, 0.001F, "Unfold uses the original fold reference");
        target.UnfoldCompleted();
        Near(update(FoldCommand::Unfold, 12.0F), -2.0F, 0.001F, "Completing unfold does not recapture pitch");
        Near(update(FoldCommand::Unfold, 12.0F, 1.0F), -1.0F, 0.001F, "Manual trim resumes after unfold");

        target.Invalidate(FoldCommand::Unfold);
        Near(update(FoldCommand::Unfold, 14.0F), 0.0F, 0.001F, "Sensor recovery starts from current pitch");
        Check(!target.FoldingAllowed(), "Recovery with the switch held cannot restart the fold motor");
        update(FoldCommand::Neutral, 14.0F);
        Check(target.FoldingAllowed(), "Neutral rearms folded motion");
        update(FoldCommand::Fold, 12.0F);
        target.BlockFolding();
        Check(!target.FoldingAllowed(), "Mechanical saturation blocks folding");
        Near(update(FoldCommand::Neutral, 16.0F, -1.0F), -1.0F, 0.001F,
             "After saturation neutral restores manual pitch from current angle");

        // Unfolded aim pitch latches 0 deg at Ready and enforces ±30 deg limits using true IMU pitch.
        const gimbal::UnfoldedAngleLimitConfig unfoldedCfg{true, -30.0F, 30.0F};
        gimbal::UnfoldedPitchReference unfoldedRef;
        unfoldedRef.Update(true, false, false, true, 2170U, 1U, 95.36F);
        Check(!unfoldedRef.Active(), "Fold/Unfold remains unlatched before endpoint settles");
        unfoldedRef.Update(true, true, false, true, 8180U, 1U, 485.0F);
        Check(unfoldedRef.Active() && unfoldedRef.ZeroRaw() == 8180U && unfoldedRef.ZeroTotalDeg() == 485.0F,
              "Settled unfold latches current pose as 0 deg origin");
        unfoldedRef.Update(true, false, true, true, 120U, 1U, 490.0F);
        Check(unfoldedRef.ZeroRaw() == 8180U && unfoldedRef.ZeroTotalDeg() == 485.0F,
              "Manual aiming freezes the unfolded 0 deg origin");

        for (int sign : {+1, -1})
        {
            const float fSign = static_cast<float>(sign);
            Near(gimbal::ClampStickForImuPitchLimit(true, true, 29.0F, 0.0F, unfoldedCfg, sign, 0.8F, 540.0F),
                 0.8F, 0.001F, "Inside ±30 deg IMU pitch, stick passes through unchanged");
            Near(gimbal::ClampStickForImuPitchLimit(true, true, 30.0F, 0.0F, unfoldedCfg, sign, fSign, 540.0F),
                 0.0F, 0.001F, "At +30 deg IMU pitch, outward stick is blocked");
            Near(gimbal::ClampStickForImuPitchLimit(true, true, 30.0F, 0.0F, unfoldedCfg, sign, -fSign * 0.5F, 540.0F),
                 -fSign * 0.5F, 0.001F, "At +30 deg IMU pitch, inward recovery stick remains allowed");
            Near(gimbal::ClampStickForImuPitchLimit(true, true, 32.0F, 0.0F, unfoldedCfg, sign, 0.0F, 540.0F),
                 0.0F, 0.001F, "Above +30 deg IMU pitch, zero stick stays zero without integrating target away");
            Near(gimbal::ClampStickForImuPitchLimit(true, true, -30.0F, 0.0F, unfoldedCfg, sign, -fSign, 540.0F),
                 0.0F, 0.001F, "At -30 deg IMU pitch, outward downward stick is blocked");
            Near(gimbal::ClampStickForImuPitchLimit(true, true, -32.0F, 0.0F, unfoldedCfg, sign, 0.0F, 540.0F),
                 0.0F, 0.001F, "Below -30 deg IMU pitch, zero stick stays zero without integrating target away");

            // Hard motor-target clamp keeps target strictly inside ±30 deg IMU even when held past limit externally.
            constexpr float kGear = 3.974F;
            const float pushedMotorDeg = -35.0F * kGear * fSign;
            const float maxMotorBound  = 30.0F * kGear;
            Near(gimbal::ClampMotorTargetForImuPitchLimit(
                     true, true, pushedMotorDeg, 0.0F, -35.0F, 0.0F, unfoldedCfg, sign, kGear),
                 0.0F, 0.01F, "Target at 0 deg stays untouched when externally pushed to -35 deg IMU");
            Near(gimbal::ClampMotorTargetForImuPitchLimit(
                     true, true, pushedMotorDeg, 200.0F, -35.0F, 0.0F, unfoldedCfg, sign, kGear),
                 maxMotorBound, 0.01F, "Out-of-range positive motor target clamps to +30 deg IMU bound");
            Near(gimbal::ClampMotorTargetForImuPitchLimit(
                     true, true, pushedMotorDeg, -200.0F, -35.0F, 0.0F, unfoldedCfg, sign, kGear),
                 -maxMotorBound, 0.01F, "Out-of-range negative motor target clamps to -30 deg IMU bound");
            Near(gimbal::ClampMotorTargetForImuPitchLimit(
                     false, true, pushedMotorDeg, 200.0F, -35.0F, 0.0F, unfoldedCfg, sign, kGear),
                 200.0F, 0.01F, "Inactive unfolded limit leaves motor target unclamped");
        }

        target.Invalidate(FoldCommand::Neutral);
        target.Update(FoldCommand::Unfold, 29.5F, 0.0F, 100.0F, 0.01F);
        target.UnfoldCompleted();
        target.Update(FoldCommand::Unfold, 29.5F, 1.0F, 100.0F, 0.1F, -30.0F, 30.0F);
        Near(target.Error(29.5F), 0.5F, 0.001F, "PlatformPitchTarget clamps IMU target at +30 deg");
        target.Invalidate(FoldCommand::Neutral);
        target.Update(FoldCommand::Unfold, -29.5F, 0.0F, 100.0F, 0.01F);
        target.UnfoldCompleted();
        target.Update(FoldCommand::Unfold, -29.5F, -1.0F, 100.0F, 0.1F, -30.0F, 30.0F);
        Near(target.Error(-29.5F), -0.5F, 0.001F, "PlatformPitchTarget clamps IMU target at -30 deg");

        unfoldedRef.Update(false, false, false, true, 2170U, 1U, 95.36F);
        Check(!unfoldedRef.Active(), "Leaving unfold resets the unfolded zero latch");

        // FoldAlignment locks Yaw until aligned to front and keeps it locked while folded/mid-unfold.
        gimbal::FoldAlignment align{};
        align.Select(FoldCommand::Fold, false, true);
        Check(align.locked && !align.aligned, "Fold command locks Yaw before folding");
        Check(!align.Update(true, 2.5F, 0.0F, 100U, 30U, 1.5F, 5.0F), "Outside tolerance does not align");
        Check(!align.Update(true, 0.5F, 8.0F, 110U, 30U, 1.5F, 5.0F), "Excess speed does not align");
        Check(!align.Update(true, 0.4F, 1.0F, 120U, 30U, 1.5F, 5.0F), "First settled frame starts dwell");
        Check(!align.Update(true, 0.4F, 1.0F, 120U, 30U, 1.5F, 5.0F), "Repeated same tick cannot satisfy dwell");
        Check(!align.Update(true, 0.4F, 1.0F, 149U, 30U, 1.5F, 5.0F), "Just before dwell time remains unaligned");
        Check(align.Update(true, 0.4F, 1.0F, 150U, 30U, 2.0F, 8.0F, 8.0F) && align.aligned,
              "Reaching dwell time with fresh ticks releases folding");
        Check(align.Update(true, 0.5F, 70.0F, 160U, 30U, 2.0F, 8.0F, 8.0F) && align.aligned,
              "Once aligned, folding reaction speed ripples do not interrupt folding");
        Check(!align.Update(true, 9.0F, 20.0F, 170U, 30U, 2.0F, 8.0F, 8.0F) && !align.aligned,
              "Large Yaw disturbance beyond abortErrorDeg revokes fold alignment");
        align.Select(FoldCommand::Neutral, true, false);
        Check(align.locked, "Neutral while folded keeps Yaw locked");
        align.Select(FoldCommand::Unfold, false, false);
        Check(align.locked, "Mid-unfold keeps Yaw locked until unfolded endpoint settles");
        align.Select(FoldCommand::Unfold, false, true);
        Check(!align.locked && !align.aligned, "Settled unfold unlocks Yaw");

        // VisionPitchHorizonEstimator: eliminates preset encoder zero offset & chassis slope while rejecting 15 ms IMU lag spikes.
        {
            gimbal::VisionPitchHorizonEstimator horizon;
            const float b0 = horizon.Update(true, 1U, 117.734F, 0.0F, -2.450F, 0.0F, +1, 1.0F, 0.001F);
            Check(horizon.Ready(), "Horizon estimator initializes immediately on first valid sample");
            Near(b0, 120.184F, 0.001F, "First sample aligns directly to true world IMU 0 deg motor angle");
            Near(b0 + (-3.583F), 116.601F, 0.001F, "Vision -3.583 deg maps to exact -3.583 deg world pitch instead of -2.450 deg");

            float motorDeg = 117.734F;
            std::array<float, 16> delayLine{};
            delayLine.fill(motorDeg - 120.184F);
            float maxHorizonDrift = 0.0F;
            for (int ms = 0; ms < 60; ++ms)
            {
                motorDeg += 250.0F * 0.001F;
                const float trueImuNow = motorDeg - 120.184F;
                const float delayedImu = delayLine[ms % 15];
                delayLine[ms % 15]     = trueImuNow;
                const float b          = horizon.Update(true, 1U, motorDeg, 250.0F, delayedImu, 0.0F, +1, 1.0F, 0.001F);
                maxHorizonDrift        = std::max(maxHorizonDrift, std::fabs(b - 120.184F));
            }
            Check(maxHorizonDrift < 0.30F, "Adaptive tau suppresses >90% of 3.75 deg 200Hz IMU lag spike during fast slew");

            for (int ms = 0; ms < 800; ++ms)
            {
                const float trueImuOnSlope = motorDeg - 112.184F;
                (void)horizon.Update(true, 1U, motorDeg, 0.0F, trueImuOnSlope, 0.0F, +1, 1.0F, 0.001F);
            }
            Near(horizon.HorizonMotorDeg(), 112.184F, 0.02F, "Horizon estimator tracks +8 deg chassis slope to zero steady-state error");
        }
    }

    std::array<std::uint8_t, rc::sbus::kFrameLength> MakeSbusFrame(
        const std::array<std::uint16_t, rc::sbus::kChannelCount>& channels,
        std::uint8_t flags = 0U)
    {
        std::array<std::uint8_t, rc::sbus::kFrameLength> frame{};
        frame[0] = rc::sbus::kFrameHead;
        frame[23] = flags;
        for (std::size_t channel = 0U; channel < channels.size(); ++channel)
        {
            for (unsigned bit = 0U; bit < 11U; ++bit)
            {
                if ((channels[channel] & (1U << bit)) == 0U)
                    continue;
                const std::size_t frameBit = channel * 11U + bit;
                frame[1U + frameBit / 8U] |= static_cast<std::uint8_t>(1U << (frameBit % 8U));
            }
        }
        frame[24] = rc::sbus::kFrameEnd;
        return frame;
    }
    std::array<float, 3> Gravity(float roll, float pitch)
    {
        roll *= angleMath::kDegToRad;
        pitch *= angleMath::kDegToRad;
        return {-kGravity * std::sin(pitch), kGravity * std::cos(pitch) * std::sin(roll),
                kGravity * std::cos(pitch) * std::cos(roll)};
    }
    // Independent rigid-body projection of a world vertical rotation into gun body axes.
    std::array<float, 3> VerticalRotation(float roll, float pitch, float rateDps)
    {
        auto gravity = Gravity(roll, pitch);
        for (float& axis : gravity) axis *= rateDps * angleMath::kDegToRad / kGravity;
        return gravity;
    }

    void Estimator()
    {
        for (float roll : {-35.0F, 0.0F, 30.0F})
            for (float pitch : {-55.0F, 0.0F, 60.0F})
                for (float rate : {-45.0F, 45.0F})
                {
                    imu::AttitudeEstimator estimator;
                    const auto acceleration = Gravity(roll, pitch);
                    const auto gyro = VerticalRotation(roll, pitch, rate);
                    auto sample = estimator.Update(acceleration, gyro, 0.0F);
                    Check(sample.valid && sample.heading_valid && sample.reference_epoch != 0U, "Tilted IMU initializes");
                    Near(sample.roll_deg, roll, 0.002F, "Roll from gravity");
                    Near(sample.pitch_deg, pitch, 0.002F, "Pitch from gravity");
                    Near(sample.heading_rate_dps, rate, 0.002F, "Body gyro projects to heading rate");
                    auto combinedGyro = gyro;
                    combinedGyro[1] += 40 * angleMath::kDegToRad * std::cos(roll * angleMath::kDegToRad);
                    combinedGyro[2] -= 40 * angleMath::kDegToRad * std::sin(roll * angleMath::kDegToRad);
                    imu::AttitudeEstimator combined;
                    Near(combined.Update(acceleration, combinedGyro, 0).heading_rate_dps, rate, 0.003F,
                         "Simultaneous gun pitch motion does not become heading rate");
                    for (int i = 0; i < 5000; ++i) sample = estimator.Update(acceleration, gyro, 0.002F);
                    Near(sample.heading_deg, rate * 10.0F, 0.12F, "Continuous heading crosses wrap without jumps");
                    Check(std::fabs(sample.yaw_deg) <= 180.0F, "Euler yaw remains wrapped");
                    const auto epoch = sample.reference_epoch;
                    estimator.Reset();
                    sample = estimator.Update(acceleration, gyro, 0.0F);
                    Check(sample.reference_epoch != epoch, "Reset changes heading reference epoch");
                    Near(sample.heading_deg, 0.0F, 0.002F, "Reset establishes new zero");
                    Check(!estimator.Update(acceleration, gyro, 0.051F).valid, "Long sampling gap invalidates estimator");
                    Check(estimator.Update(acceleration, gyro, 0.0F).reference_epoch != sample.reference_epoch,
                          "Sampling gap creates a new reference");
                }
        imu::AttitudeEstimator estimator;
        auto sample = estimator.Update(Gravity(0.0F, 85.0F), {}, 0.0F);
        Check(sample.valid && !sample.heading_valid, "Near vertical keeps attitude but rejects heading control");
        const float nan = std::numeric_limits<float>::quiet_NaN();
        Check(!estimator.Update({0, 0, kGravity}, {nan, 0, 0}, 0.002F).valid, "NaN gyro invalidates sample");
        Check(!estimator.Update({}, {}, 0.0F).valid, "No gravity cannot initialize");
        const imu::Rotation mounting{{{0, 1, 0}, {-1, 0, 0}, {0, 0, 1}}};
        Check(imu::ValidRotation(mounting), "Proper mounting rotation accepted");
        auto reflected = mounting;
        reflected[2][2] = -1;
        Check(!imu::ValidRotation(reflected), "Reflection rejected");
        const auto rotated = imu::Rotate(mounting, {1, 2, 3});
        Near(rotated[0], 2, 0, "Mounting swaps X");
        Near(rotated[1], -1, 0, "Mounting reverses Y");
    }

    void Target()
    {
        gimbal::InertialYawTarget target;
        Check(target.Update(179, 1, 1, 120, 30, 0.01F), "First target update accepted");
        Near(target.Target(), 179, 0, "Enable anchors target without joystick jump");
        target.Update(179, 1, 1, 120, 30, 0.01F);
        Near(target.Target(), 180.2F, 0.001F, "Joystick advances heading across wrap");
        target.Update(181, 1, 0, 120, 30, 0.01F);
        Near(target.Target(), 180.2F, 0.001F, "Released joystick holds world target while chassis turns");
        for (int i = 0; i < 1000; ++i) target.Update(181, 1, 1, 120, 30, 0.01F);
        Near(target.Target(), 211, 0.001F, "Blocked actuator cannot accumulate multi-turn target");
        target.Update(-1, 2, 1, 120, 30, 0.01F);
        Near(target.Target(), -1, 0, "IMU reinitialization anchors without chasing old heading");
        Check(!target.Update(0, 2, 0, 120, 30, 0.1F) && !target.Ready(), "Scheduling gap resets target");
        Check(target.Update(27, 2, 0, 120, 30, 0.01F), "Target recovers after data restored");
        Near(target.Target(), 27, 0, "Recovery anchors to current heading");
        Check(!target.Update(0, 0, 0, 120, 30, 0.01F), "Zero epoch rejected");

        // InertialYawTarget::Home drives toward chassis front (raw=296 with kYawZeroRaw=4392, offset=180) along shortest arc.
        gimbal::InertialYawTarget homeTarget;
        float yawAngle = -723.85F; // Matches live bench reading near raw=87 (+9.185 deg from front raw=296).
        float relErr = 9.185F;
        for (int i = 0; i < 100; ++i)
        {
            Check(homeTarget.Home(yawAngle, relErr, 1U, 360.0F, 30.0F, 0.01F), "Home update succeeds");
            const float delta = homeTarget.Target() - yawAngle;
            yawAngle += delta;
            relErr += delta;
        }
        Near(relErr, 0.0F, 0.001F, "Home converges relative heading error to zero (front)");
        Near(homeTarget.Rate(), 0.0F, 0.001F, "Home zeroes velocity feedforward upon arrival");
        homeTarget.Reset();
        Check(homeTarget.Home(10.0F, -170.0F, 1U, 360.0F, 30.0F, 0.01F), "First Home tick anchors at current yaw");
        Near(homeTarget.Target(), 10.0F, 0.001F, "First Home tick does not jump target");
        Check(homeTarget.Home(10.0F, -170.0F, 1U, 360.0F, 30.0F, 0.01F), "Second Home tick advances across +/-180");
        Check(homeTarget.Target() > 10.0F && homeTarget.Rate() > 0.0F,
              "Home takes shortest arc from -170 deg toward 0 deg");

        const MotorAngleLimits travel{true, false, 8190U, -3.0F, 3.0F};
        for (bool reverse : {false, true})
        {
            const float sign = reverse ? -1.0F : 1.0F;
            MotorAngleTarget preset;
            Check(preset.Sync(travel, 360.0F, travel.zero_raw, 1U, reverse), "Preset anchors to current turn");
            Check(preset.StepToRaw(travel, 14U, reverse, 10.0F, 0.05F), "Preset crosses encoder zero");
            Near(preset.Target(), 360.0F + sign * 0.5F, 0.001F, "Preset respects the rate limit");
            const float endpoint = 360.0F + sign * 16.0F * (360.0F / 8192.0F);
            for (int i = 0; i < 2; ++i)
            {
                Check(preset.StepToRaw(travel, 14U, reverse, 10.0F, 0.05F), "Preset remains valid at the destination");
                Near(preset.Target(), endpoint, 0.001F, "Preset stops and holds at the requested count");
            }
            Check(!preset.StepToRaw(travel, 200U, reverse, 10.0F, 0.05F), "Out-of-travel preset is rejected");
            Check(!preset.StepToRaw(travel, 8192U, reverse, 10.0F, 0.05F), "Invalid raw count is rejected");
            Near(preset.Target(), endpoint, 0.001F, "Rejected preset leaves target unchanged");
        }
    }

    void Follow()
    {
        using gimbal::SelectYawFeedback;
        using gimbal::YawFeedbackSource;
        Check(SelectYawFeedback(true, true) == YawFeedbackSource::Examen,
              "Spin prefers fresh EXAMEN heading even with wheel odometry");
        Check(SelectYawFeedback(true, false) == YawFeedbackSource::Examen,
              "Spin can hold inertial heading without wheel odometry");
        Check(SelectYawFeedback(false, true) == YawFeedbackSource::WheelOdometry,
              "Stale EXAMEN heading falls back to wheel odometry");
        Check(SelectYawFeedback(false, false) == YawFeedbackSource::MotorEncoder,
              "Yaw falls back to the motor encoder when both world references are unavailable");

        const chassis::FollowConfig config;
        for (float sign : {-1.0F, 1.0F})
        {
            chassis::YawFollower follower;
            float previous = 0.0F, output = 0.0F;
            for (int i = 0; i < 1000; ++i)
            {
                Check(follower.Update(config, sign * 40, 0, 0, 0.001F, output), "Follow update succeeds");
                Check(std::fabs(output) <= config.max_yaw_dps, "Follow speed remains bounded");
                Check(std::fabs(output - previous) <= config.acceleration_dps2 * 0.001F + 0.00001F,
                      "Follow acceleration remains bounded");
                previous = output;
            }
            const float reference = std::min(config.max_yaw_dps, config.angle_gain_per_s * (40 - config.deadband_deg));
            const float afterOneSecond = std::min({reference * (1 + config.rate_feedback_gain),
                                                  config.max_yaw_dps, config.acceleration_dps2});
            Near(output, sign * afterOneSecond, 0.001F, "Chassis turns toward actual gun direction");
            follower.Reset();
            follower.Update(config, sign * 359, 0, 0, 0.001F, output);
            Near(output, 0, 0, "Angle wrapping and deadband suppress center jitter");
            follower.Update(config, sign * 359 + sign * 0.5F, 0, 0, 0.001F, output);
            Near(output, 0, 0, "Small wrap-crossing error stays inside deadband");
            Check(!follower.Update(config, 40, 0, 0, 0.1F, output), "Follow rejects scheduling gap");
            Near(output, 0, 0, "Invalid follow update clears output");
        }
        chassis::YawFollower follower;
        float output = 0;
        for (int i = 0; i < 1000; ++i) follower.Update(config, 0, 3, 3, 0.001F, output);
        Near(output, 3, 0.001F, "Actual gun rate feedforward allows coordinated aiming");
        for (int i = 0; i < 1000; ++i) follower.Update(config, 0, 0, 2, 0.001F, output);
        Check(output < 0, "Chassis IMU rate feedback damps unwanted rotation");
        for (float sign : {-1.0F, 1.0F})
        {
            const float targetHeading = -sign * 155.0F;
            const auto initial = gimbal::ComposeWorldYaw(sign * 175, 0, sign * 30, 0);
            Near(initial.heading_deg, targetHeading, 0.001F, "The encoder world heading wraps across 180");
            gimbal::InertialYawTarget worldTarget;
            Check(worldTarget.Update(initial.heading_deg, 1, 0, 360, 30, 0.01F), "Capture the world target");

            const float bodyHeading = -sign * 170.0F;
            const auto halfway = gimbal::ComposeWorldYaw(bodyHeading, sign * 40, sign * 15, -sign * 40);
            Near(halfway.heading_deg, targetHeading, 0.001F, "Opposite relative motion holds the world heading");
            Near(halfway.rate_dps, 0, 0, "Opposite yaw rates cancel");
            Check(worldTarget.Update(halfway.heading_deg, 1, 0, 360, 30, 0.01F), "Hold through body rotation");
            Near(worldTarget.Target(), targetHeading, 0.001F, "Compensation preserves the chassis target");
            Near(chassis::HeadingFollowRate(config, worldTarget.Target(), bodyHeading, 0.0F),
                 sign * std::min(config.max_yaw_dps, (15.0F - config.deadband_deg) * config.angle_gain_per_s), 0.001F,
                 "The base continues turning after the gimbal starts compensating");
            Near(chassis::HeadingFollowRate(config, sign * (config.deadband_deg + 0.05F), 0.0F, 0.0F),
                 sign * (0.05F * config.angle_gain_per_s), 0.001F,
                 "Continuous deadband avoids step jump at the deadband boundary");
            Near(chassis::HeadingFollowRate(config, worldTarget.Target(), targetHeading, sign * 0.5F), 0, 0,
                 "The base stops when both headings match");
            Near(chassis::HeadingFollowRate(config, sign * 20.0F, 0.0F, sign * 40.0F),
                 sign * ((20.0F - config.deadband_deg) * config.angle_gain_per_s - 40.0F * config.rate_feedback_gain),
                 0.001F,
                 "Measured yaw damping slows rotation toward the target");
            Near(chassis::HeadingFollowRate(config, sign * 20.0F, 0.0F, -sign * 40.0F),
                 sign * ((20.0F - config.deadband_deg) * config.angle_gain_per_s + 40.0F * config.rate_feedback_gain),
                 0.001F,
                 "Measured yaw damping opposes rotation away from the target");
            Near(chassis::HeadingFollowRate(config, targetHeading, targetHeading, sign * 40.0F),
                 -sign * 40.0F * config.rate_feedback_gain, 0.001F,
                 "Heading alignment still damps residual chassis rotation");
        }

        // EXAMEN inertial target projection into chassis wheel-odometry frame.
        {
            // Turret disturbance (-20 deg) with stationary chassis: odometry follow target stays unchanged.
            const auto disturbedOdom = gimbal::ComposeWorldYaw(12.0F, 0.0F, -20.0F, 0.0F);
            Near(gimbal::ProjectOdometryFollowTargetDeg(disturbedOdom.heading_deg, -110.0F, -130.0F),
                 12.0F, 0.001F, "Inertial projection ignores pure turret disturbance");
            // Chassis ground slip (-0.8 deg) after turret holds EXAMEN target: chassis aligns to slipped relative angle.
            const auto slippedOdom = gimbal::ComposeWorldYaw(12.0F, 0.0F, -0.8F, 0.0F);
            Near(gimbal::ProjectOdometryFollowTargetDeg(slippedOdom.heading_deg, -110.0F, -110.0F),
                 11.2F, 0.001F, "Inertial projection lets chassis follow ground-slipped relative heading");
            // Stick command (+30 deg) across +-180 wrap projects accurately into odometry frame.
            const auto wrappedOdom = gimbal::ComposeWorldYaw(170.0F, 0.0F, 0.0F, 0.0F);
            Near(gimbal::ProjectOdometryFollowTargetDeg(wrappedOdom.heading_deg, -165.0F, 165.0F),
                 -160.0F, 0.001F, "Inertial projection wraps across +-180 deg");
        }

        // Yaw stick-release braking anchor trims slewing lead to short physical stop distance.
        {
            gimbal::InertialYawTarget brakeTarget;
            Check(brakeTarget.Update(10.0F, 1U, 0.0F, 360.0F, 45.0F, 0.001F), "Init brake target");
            for (int i = 0; i < 40; ++i)
                Check(brakeTarget.Update(10.0F, 1U, 1.0F, 360.0F, 45.0F, 0.001F), "Advance leading target");
            Check(brakeTarget.Target() > 20.0F, "Target leads while slewing");
            Check(brakeTarget.AnchorBrake(12.0F, 200.0F, 1U, 5000.0F, 45.0F), "AnchorBrake succeeds");
            Near(brakeTarget.Target(), 16.0F, 0.001F, "AnchorBrake trims lead to v^2/(2a) = 4 deg");
            Near(brakeTarget.Rate(), 0.0F, 0.0F, "AnchorBrake zeros target rate");
            Check(brakeTarget.AnchorBrake(12.0F, -100.0F, 1U, 5000.0F, 45.0F), "AnchorBrake supports negative speed");
            Near(brakeTarget.Target(), 11.0F, 0.001F, "AnchorBrake trims negative speed symmetrically");
            Check(!brakeTarget.AnchorBrake(12.0F, 100.0F, 2U, 5000.0F, 45.0F), "AnchorBrake rejects mismatched epoch");
            Check(!brakeTarget.AnchorBrake(12.0F, 100.0F, 1U, 0.0F, 45.0F), "AnchorBrake rejects non-positive accel");
        }

        // Vision 0x10 external Yaw tracking: shortest-arc wrap, lead clamp, rate clamp, NaN rejection.
        {
            gimbal::InertialYawTarget extTarget;
            Check(extTarget.TrackExternal(175.0F, -175.0F, 120.0F, 3U, 360.0F, 45.0F), "TrackExternal wraps +-180");
            Near(extTarget.Target(), 185.0F, 0.001F, "TrackExternal takes +10 deg shortest arc across +-180");
            Near(extTarget.Rate(), 120.0F, 0.001F, "TrackExternal preserves valid rate feedforward");
            Check(extTarget.TrackExternal(10.0F, 100.0F, 900.0F, 3U, 360.0F, 45.0F), "TrackExternal clamps large jump");
            Near(extTarget.Target(), 55.0F, 0.001F, "TrackExternal clamps target lead to +-maxLeadDeg");
            Near(extTarget.Rate(), 360.0F, 0.001F, "TrackExternal clamps rate to maxRateDps");
            Check(!extTarget.TrackExternal(10.0F, std::numeric_limits<float>::quiet_NaN(), 0.0F, 3U, 360.0F, 45.0F),
                  "TrackExternal rejects NaN target");
            Check(!extTarget.Ready(), "Invalid TrackExternal resets readiness");
        }

        chassis::YawOdometry odometry{.heading_cdeg = -18000, .epoch = 3, .version = chassis::kYawOdometryVersion};
        Check(chassis::YawOdometryValid(odometry), "Wheel odometry has a valid heading reference");
        chassis::YawFollowState goal{.flags = chassis::kYawFollowHeadingTargetValid,
                                     .target_world_yaw_cdeg = 18000, .odometry_epoch = odometry.epoch};
        Check(chassis::HeadingTargetMatchesOdometry(goal, odometry.epoch), "Accept a goal in the current reference");
        Check(!chassis::HeadingTargetMatchesOdometry(goal, 4), "A rebased odometer rejects an old goal");
        goal.flags = 0;
        Check(!chassis::HeadingTargetMatchesOdometry(goal, odometry.epoch), "An inactive gimbal cannot drive yaw");
        odometry.epoch = 0;
        Check(!chassis::YawOdometryValid(odometry), "Unavailable wheel odometry cannot stabilize yaw");

        float vx = 0, vy = 0;
        Check(chassis::GimbalToChassis(90, 1, 0, vx, vy), "Gun frame translation converts");
        Near(vx, 0, 0.00001F, "Gun forward at 90 deg has no chassis X component");
        Near(vy, 1, 0.00001F, "Gun forward at 90 deg moves chassis left");
        chassis::GimbalToChassis(-90, 0, 1, vx, vy);
        Near(vx, 1, 0.00001F, "Gun left at -90 deg moves chassis forward");
    }

    void FeederContinuous()
    {
        using feeder::Trigger;
        using Switch = rc::CH_SW_Status_c;
        shoot::WheelBrake brake;
        shoot::ControlInput stop{true, false, 36000, 36000, true};
        auto coast = [&](float speed) { return brake.Update(stop, false, speed, 0.001F); };
        auto arm = [&] {
            stop.wheels_requested = true;
            Check(brake.Update(stop, true, 36000, 0.001F) == 0, "No braking under power");
            stop.wheels_requested = false;
        };
        Check(coast(36000) == 0, "No braking on boot");
        arm();
        Check(coast(36000) == -800 && coast(3000) > -800 && coast(3000) < 0, "Bounded brake tapers");
        Check(coast(300) == 0 && coast(600) == 0, "No restart after release");
        arm();
        Check(coast(-600) == 0, "No reverse drive");
        arm();
        stop.allowed = false;
        Check(coast(36000) == 0, "Emergency stop cancels braking");
        stop.allowed = true;
        Check(coast(36000) == 0, "No automatic rearm");
        arm();
        stop.feedback_fresh = false;
        Check(coast(36000) == 0, "Feedback loss cancels braking");
        stop.feedback_fresh = true;
        arm();
        for (int i = 0; i < 8100; ++i) coast(36000);
        Check(coast(36000) == 0, "Brake timeout");
        shoot::Controller wheels({6000, 6000, 300, 200});
        shoot::ControlInput input{true, true, 6000, 6000, true};
        for (unsigned ms = 0; ms < 1250; ++ms) wheels.Update(input, ms, 0.001F);
        const auto ready = wheels.Update(input, 1250, 0.001F);
        Check(ready.wheels_ready && ready.feed_permitted, "Both wheels have settled");
        auto checkStop = [&](uint32_t now, const char* message) {
            const auto out = wheels.Update(input, now, 0.001F);
            Check(!out.wheels_enabled && !out.wheels_ready && !out.feed_permitted && out.wheel_speed_dps == 0, message);
        };
        input.feedback_fresh = false;
        checkStop(1251, "Lost feedback stops both wheels");
        input.feedback_fresh = true;
        auto restarted = wheels.Update(input, 1252, 0.001F);
        Check(restarted.wheels_enabled && !restarted.wheels_ready && !restarted.feed_permitted,
              "Recovery requires fresh spin-up");
        Near(restarted.wheel_speed_dps, 6.0F, 0.00001F, "Recover from zero speed");
        input.allowed = false;
        checkStop(1253, "Safety withdrawal clears targets during spin-up");
        input.allowed = true;
        wheels.Update(input, 1254, 0.001F);
        input.wheels_requested = false;
        checkStop(1255, "CH5 low clears targets");
        input.wheels_requested = true;
        for (unsigned ms = 1260; ms < 2510; ++ms) wheels.Update(input, ms, 0.001F);
        Check(wheels.Update(input, 2510, 0.001F).wheels_ready, "Requalify after ramp and dwell");
        input.left_speed_dps = 5000;
        const auto dip = wheels.Update(input, 2511, 0.001F);
        Check(!dip.wheels_ready && dip.feed_permitted, "Normal speed dip preserves permission");
        input.right_speed_dps = 0;
        Check(!wheels.Update(input, 2512, 0.001F).feed_permitted, "Stopped wheel revokes permission");
        input.left_speed_dps = input.right_speed_dps = 6000;
        Check(!wheels.Update(input, 2513, 0.001F).feed_permitted, "Wheel restart requires qualification");
        shoot::FeederRequest request;
        Check(request.Update(true, false, Switch::DOWN, false) == Trigger::Stop &&
              request.Update(true, true, Switch::MIDDLE, false) == Trigger::Stop &&
              request.Update(true, true, Switch::DOWN, false) == Trigger::Stop, "No queued startup");
        Check(request.Update(true, true, Switch::UP, false) == Trigger::Ready &&
              request.Update(true, true, Switch::MIDDLE, false) == Trigger::Ready &&
              request.Update(true, true, Switch::DOWN, false) == Trigger::Run &&
              request.Update(true, true, Switch::MIDDLE, false) == Trigger::Run &&
              request.Update(true, dip.feed_permitted, Switch::DOWN, false) == Trigger::Run,
              "SWA hysteresis preserves arming and run across transitional MIDDLE frames");
        Check(request.Update(true, true, Switch::UP, false) == Trigger::Ready &&
              request.Update(false, true, Switch::DOWN, false) == Trigger::Stop &&
              request.Update(true, true, Switch::MIDDLE, false) == Trigger::Stop &&
              request.Update(true, true, Switch::DOWN, false) == Trigger::Stop, "Recovery needs UP");

        shoot::FeederRequest single;
        Check(single.Update(true, true, Switch::UP, true) == Trigger::Stop &&
              single.Update(true, true, Switch::DOWN, true) == Trigger::Single &&
              single.Update(true, true, Switch::MIDDLE, true) == Trigger::Single &&
              single.Update(true, true, Switch::DOWN, true) == Trigger::Single,
              "Single mode fires once per SWA press");
        Check(single.Update(true, true, Switch::UP, true) == Trigger::Stop &&
              single.Update(true, true, Switch::DOWN, true) == Trigger::Single,
              "Single mode requires SWA release before the next shot");
        Check(single.Update(false, true, Switch::DOWN, true) == Trigger::Stop, "Single mode stops on lost permission");

        feeder::Controller controller;
        feeder::Feedback fb{.angle_deg = -1345.0F};
        auto step = [&](Trigger trigger, uint32_t ms, bool allowed = true) {
            return controller.Update(trigger, allowed, fb, ms, 0.001F);
        };
        auto start = [&](uint32_t ms) {
            Check(!step(Trigger::Ready, ms).enabled, "UP cannot start motion");
            const auto out = step(Trigger::Run, ms + 1);
            Check(out.enabled && !out.position_mode && out.speed_dps > 0, "Run uses speed loop");
        };
        Check(!step(Trigger::Run, 0).enabled, "Startup with trigger high cannot fire");
        Check(!step(Trigger::Stop, 1).enabled && !step(Trigger::Run, 2).enabled, "Stop cannot arm Run without Ready");
        feeder::Controller singleController;
        feeder::Feedback singleFb{.angle_deg = 0.0F};
        Check(!singleController.Update(Trigger::Stop, true, singleFb, 0, 0.001F).enabled,
              "Stop arms a queued single shot");
        const auto singleOut = singleController.Update(Trigger::Single, true, singleFb, 1, 0.001F);
        Check(singleOut.enabled && !singleOut.position_mode && singleOut.speed_dps > 0.0F,
              "Single drives a fixed-speed move");
        singleFb.angle_deg += feeder::Config{}.shot_angle_deg;
        singleFb.speed_dps = 0.0F;
        const auto singleDone = singleController.Update(Trigger::Single, true, singleFb, 2, 0.001F);
        Check(!singleDone.enabled && singleDone.state == feeder::State::Idle,
              "Single completes within tolerance");
        start(10);
        constexpr float cruise = feeder::Config{}.speed_rpm * feeder::kRpmToDegPerSec;
        PIDInstance pi;
        Check(pi.Configure(feeder::kSpeedPid), "Production feeder PI configures");
        Near(pi.Update(60, 0, 0.001F), 150.30F, 0.01F, "10 RPM error with feeder PI 2.5/5.0");
        Near(pi.Update(600, 0, 0.001F), 1503.30F, 0.01F, "100 RPM error with accumulated integral");
        pi.Reset();
        for (unsigned ms = 2; ms <= 151; ++ms)
        {
            const auto ramp = step(Trigger::Run, 10 + ms);
            Near(ramp.speed_dps, cruise * std::min(1.0F, ms / 150.0F), 0.2F, "Bounded 150 ms speed ramp");
        }
        fb.angle_deg += 100 * feeder::kRotorDegPerSlot;
        Near(step(Trigger::Run, 10010).speed_dps, cruise, 0.1F, "No slot or time cutoff");
        Check(!step(Trigger::Ready, 10011).enabled && !step(Trigger::Ready, 10012).enabled &&
              step(Trigger::Run, 10013).enabled, "UP stops and multi-frame Ready stays armed");
        Check(!step(Trigger::Run, 10014, false).enabled && !step(Trigger::Run, 10015).enabled,
              "No automatic restart after lost permission");
        start(10100);
        ++fb.angle_epoch;
        Check(!step(Trigger::Run, 10102).enabled && !step(Trigger::Run, 10103).enabled, "Encoder reset stops");
        start(10200);
        fb.current_raw = 8000;
        Check(step(Trigger::Run, 10202).speed_dps > 0.0F, "Initial stall starts timer");
        const auto rev1 = step(Trigger::Run, 10382);
        Check(rev1.enabled && rev1.state == feeder::State::Reversing && rev1.speed_dps < 0.0F,
              "Stall triggers automatic reverse unjam #1");
        const auto res1 = step(Trigger::Run, 10482);
        Check(res1.enabled && res1.state == feeder::State::Continuous && res1.speed_dps > 0.0F,
              "Reverse #1 automatically resumes continuous feed");
        const auto rev2 = step(Trigger::Run, 10662);
        Check(rev2.enabled && rev2.state == feeder::State::Reversing && rev2.speed_dps < 0.0F,
              "Persistent jam triggers reverse unjam #2");
        const auto res2 = step(Trigger::Run, 10762);
        Check(res2.enabled && res2.state == feeder::State::Continuous && res2.speed_dps > 0.0F,
              "Reverse #2 resumes continuous feed for final attempt");
        Check(!step(Trigger::Run, 10942).enabled && !step(Trigger::Run, 10943).enabled,
              "Third consecutive hard stall fails closed until UP");
        fb.current_raw = 0;
        for (auto old : {Trigger::Continuous, Trigger::Burst50, Trigger::BurstHold, Trigger::Stop})
        {
            start(11000);
            Check(!step(old, 11002).enabled && !step(Trigger::Run, 11003).enabled, "Fail closed");
        }
    }

    void Freshness()
    {
        chassis::InertialFollow estimate{};
        chassis::YawFollowState imu{};
        imu.flags = chassis::kYawFollowRequiredFlags | chassis::kYawFollowInertialTarget;
        imu.version = chassis::kYawFollowVersion;
        auto update = [&](float wheelRate, unsigned age = 0) {
            return estimate.Update(imu, age, -1, 180, {}, 0.001F, true, wheelRate);
        };
        for (int sign : {-1, 1})
        {
            imu.relative_yaw_cdeg = sign * 15000;
            imu.world_yaw_cdeg = -sign * 17000;
            imu.target_world_yaw_cdeg = imu.world_yaw_cdeg;
            imu.world_yaw_rate_ddps = sign * 150;
            imu.relative_rate_ddps = -sign * 850;
            Check(update(sign * 100), "Inertial target works without chassis IMU or wheel epoch");
            Near(estimate.heading_deg, sign * 160, 0.001F, "Mounted encoder and IMU cross the heading wrap");
            Near(estimate.rate_dps, sign * 100, 0.001F, "Relative motion is removed from world rate");
            Check(estimate.yaw_request_dps * sign > 0, "Shortest turn across wrap");
            imu.target_world_yaw_cdeg = -sign * 11000;
            Check(update(sign * 100), "Fresh target at 90 degrees remaining");
            Near(estimate.yaw_request_dps, sign * std::sqrt(2.0F * 576.0F * 89.0F), 0.01F,
                 "Stopping distance bounds high-speed yaw");
        }
        for (int i = 0; i < 500; ++i) Check(update(260), "Sustained wheel disagreement");
        Near(estimate.translation_scale, 0.75F, 0.001F, "Limit translation on sustained disagreement");
        Check(!update(260, 20) && !estimate.valid && estimate.translation_scale == 1.0F,
              "Stale frame clears slip history and inertial output");
        imu.flags |= chassis::kYawFollowHeadingTargetValid;
        imu.odometry_epoch = 1;
        Check(!update(0) && !chassis::HeadingTargetMatchesOdometry(imu, 1), "Reject mixed reference frames");
        imu.flags = chassis::kYawFollowRequiredFlags | chassis::kYawFollowInertialTarget;
        imu.odometry_epoch = 0;
        imu.relative_rate_ddps = -30000;
        Check(!update(0), "Reject implausible body rate");
        chassis::YawFollowState state{};
        state.flags = chassis::kYawFollowRequiredFlags;
        state.version = chassis::kYawFollowVersion;
        state.encoder_age_ms = state.imu_age_ms = 2;
        Check(chassis::FollowFeedbackFresh(state, 0), "Fresh sensor state accepted");
        auto encoderOnly = state;
        encoderOnly.flags = chassis::kYawFollowEncoderValid;
        encoderOnly.imu_age_ms = UINT16_MAX;
        Check(chassis::YawEncoderFeedbackFresh(encoderOnly, 0), "Gimbal-frame translation needs only encoder feedback");
        Check(chassis::YawEncoderFeedbackFresh(encoderOnly, 27), "Yaw encoder age below 40 ms accepted");
        Check(!chassis::YawEncoderFeedbackFresh(encoderOnly, 28), "Yaw encoder age of exactly 40 ms rejected");
        Check(!chassis::FollowFeedbackFresh(encoderOnly, 0), "Legacy automatic following still needs inertial feedback");
        Check(chassis::FollowFeedbackFresh(state, 17), "Source age plus receipt age below boundary accepted");
        Check(!chassis::FollowFeedbackFresh(state, 18), "Exact age boundary rejected including transport margin");
        for (uint8_t flag : {chassis::kYawFollowEncoderValid, chassis::kYawFollowInertialValid, chassis::kYawFollowStabilized})
        {
            state.flags = chassis::kYawFollowRequiredFlags & ~flag;
            Check(!chassis::FollowFeedbackFresh(state, 0), "Every source/actuator validity flag is required");
        }
        state.flags = chassis::kYawFollowRequiredFlags;
        state.version++;
        Check(!chassis::FollowFeedbackFresh(state, 0), "Wrong protocol version rejected");
        state.version = chassis::kYawFollowVersion;
        state.encoder_age_ms = UINT16_MAX;
        Check(!chassis::FollowFeedbackFresh(state, UINT32_MAX), "Age arithmetic never wraps fresh");
        state.encoder_age_ms = 0;
        state.relative_yaw_cdeg = 18001;
        Check(!chassis::FollowFeedbackFresh(state, 0), "Out-of-range relative angle rejected");
        Check(angleMath::Fresh(3, UINT32_MAX - 2, 10, 1000), "Tick wrapping remains fresh");
        Check(!angleMath::Fresh(10, 0, 10, 1000), "Exact timeout stops feedback");
        Check(!angleMath::Fresh(1, 0, 10, 0), "Missing tick frequency rejected");
        Check(angleMath::AgeMs(1, 0, 2000) == 1U, "Fractional millisecond age rounds up");
        Check(angleMath::AgeMs(100000, 0, 1000) == UINT16_MAX, "Long ages saturate");
        Near(MotorEncoderDelta(8190, 2) * (360.0F / 8192.0F), 4 * (360.0F / 8192.0F), 0,
             "Absolute encoder relative angle crosses zero correctly");
        const float beforeSpanWrap = 12.499F;
        const float wirePositionAfterWrap = -12.499F;
        const float continuousAfterWrap = wirePositionAfterWrap + 25.0F;
        const auto beforeRaw = MotorRawAngleFromRadians(beforeSpanWrap);
        const auto afterRaw = MotorRawAngleFromRadians(continuousAfterWrap);
        Near(MotorEncoderDelta(beforeRaw, afterRaw) * (360.0F / 8192.0F),
             0.002F * angleMath::kRadToDeg, 0.05F,
             "MIT 25-rad protocol wrap does not create a false chassis alignment jump");

        state.relative_yaw_cdeg = -4500;
        state.encoder_age_ms = state.imu_age_ms = 2;
        state.flags |= chassis::kYawFollowHeadingTargetValid;
        state.target_world_yaw_cdeg = -13500;
        state.odometry_epoch = 7;
        state.world_yaw_cdeg = 12345;
        state.relative_rate_ddps = -1234;
        const auto* bytes = reinterpret_cast<const uint8_t*>(&state);
        interboard::wire::Frame frame{};
        interboard::wire::PayloadView view{};
        Check(interboard::wire::EncodeFd(chassis::kYawFollowTopicId, 5, bytes, sizeof(state), frame) &&
              frame.length == 24 && interboard::wire::DecodeFd(frame, view), "Follow payload fits a 24-byte FD frame");
        chassis::YawFollowState decoded{};
        std::memcpy(&decoded, view.bytes, sizeof(decoded));
        Check(decoded.world_yaw_cdeg == 12345 && decoded.relative_rate_ddps == -1234 &&
              decoded.relative_yaw_cdeg == -4500 && decoded.target_world_yaw_cdeg == -13500 &&
              chassis::FollowFeedbackFresh(decoded, 0) && chassis::HeadingTargetMatchesOdometry(decoded, 7),
              "Follow heading and reference survive the FD wire codec");
        interboard::wire::ClassicAssembly assembly;
        bool complete = false;
        interboard::wire::EncodeClassic(chassis::kYawFollowTopicId, 5, 0, bytes, 6, frame);
        frame.received_tick = 100;
        Check(assembly.Accept(frame, sizeof(state), 5, complete) && !complete, "Classic first fragment accepted");
        interboard::wire::EncodeClassic(chassis::kYawFollowTopicId, 5, 1, bytes + 6, 6, frame);
        frame.received_tick = 102;
        Check(assembly.Accept(frame, sizeof(state), 5, complete) && !complete, "Classic second fragment accepted");
        interboard::wire::EncodeClassic(chassis::kYawFollowTopicId, 5, 2, bytes + 12, 6, frame);
        frame.received_tick = 104;
        Check(assembly.Accept(frame, sizeof(state), 5, complete) && !complete, "Classic third fragment accepted");
        interboard::wire::EncodeClassic(chassis::kYawFollowTopicId, 5, 3, bytes + 18, 2, frame);
        frame.received_tick = 106;
        Check(assembly.Accept(frame, sizeof(state), 5, complete) && complete, "Classic follow payload assembles");
        std::memcpy(&decoded, assembly.bytes.data(), sizeof(decoded));
        Check(decoded.relative_yaw_cdeg == -4500 && decoded.target_world_yaw_cdeg == -13500 &&
              decoded.world_yaw_cdeg == 12345 && decoded.relative_rate_ddps == -1234 &&
              chassis::HeadingTargetMatchesOdometry(decoded, 7), "Classic fragments retain signed headings");

        const chassis::YawOdometry odometry{.heading_cdeg = -17000, .rate_ddps = -400,
                                            .epoch = 7, .version = chassis::kYawOdometryVersion};
        Check(interboard::wire::EncodeFd(chassis::kYawOdometryTopicId, 6,
              reinterpret_cast<const uint8_t*>(&odometry), sizeof(odometry), frame) &&
              frame.length == 12 && interboard::wire::DecodeFd(frame, view), "Wheel odometry fits a 12-byte FD frame");
        chassis::YawOdometry decodedOdometry{};
        std::memcpy(&decodedOdometry, view.bytes, sizeof(decodedOdometry));
        Check(chassis::YawOdometryValid(decodedOdometry) && decodedOdometry.heading_cdeg == -17000 &&
              decodedOdometry.rate_ddps == -400 && decodedOdometry.epoch == 7,
              "The actual wire codec retains the measured chassis heading and rate");
    }

    void Remote()
    {
        rc::RC_Data_s remote{};
        using Switch = rc::CH_SW_Status_c;
        for (auto left : {Switch::UP, Switch::MIDDLE, Switch::DOWN})
            for (auto right : {Switch::UP, Switch::MIDDLE, Switch::DOWN})
            {
                remote.CH9_SWC_e = left;
                remote.CH10_SWD_e = right;
                const auto expected = right == Switch::DOWN ? chassis::Mode::Disabled :
                    left == Switch::UP ? chassis::Mode::GimbalFrame :
                    left == Switch::MIDDLE ? chassis::Mode::WorldFrame : chassis::Mode::Spin;
                Check(robot::SelectChassisMode(remote, true) == expected,
                      "SWC UP uses gimbal frame, MIDDLE uses world frame, DOWN starts spin");
                Check(robot::SelectChassisMode(remote, false) == chassis::Mode::Disabled, "Safety off selects disabled");
            }
    }

    void WheelCurrentFeedforward()
    {
        PIDInstance speedPi;
        Check(speedPi.Configure({.kp = 1.0F, .ki = 1.0F, .output_min = -150.0F, .output_max = 150.0F,
                                .integral_min = -100.0F, .integral_max = 100.0F}), "Configure wheel speed PI");
        for (const float direction : {-1.0F, 1.0F})
        {
            const float feedforward = direction * 131.072F;
            Near(speedPi.Update(direction, direction, 0.001F, feedforward), feedforward, 0.001F,
                 "Wheel current includes the signed feedforward at zero speed error");
            Near(speedPi.Update(direction * 100.0F, 0.0F, 1.0F, feedforward), direction * 150.0F, 0.001F,
                 "Sum of wheel PI and feedforward respects the configured current limit");
            Near(speedPi.Update(0.0F, 0.0F, 1.0F), 0.0F, 0.001F,
                 "Saturation with feedforward prevents integral buildup on stop");
        }
    }

    void CardinalWheelTest()
    {
        using Wheels = std::array<float, chassis::kWheelCount>;
        constexpr float speed = 120.0F;
        Check(chassis::CardinalWheelTargets(10, 0, speed) == Wheels{speed, speed, speed, speed},
              "Wheel test forward drives all four logically forward");
        Check(chassis::CardinalWheelTargets(-10, 0, speed) == Wheels{-speed, -speed, -speed, -speed},
              "Wheel test backward reverses all four");
        Check(chassis::CardinalWheelTargets(0, 10, speed) == Wheels{-speed, speed, speed, -speed},
              "Wheel test left follows FL/FR/BL/BR signs");
        Check(chassis::CardinalWheelTargets(0, -10, speed) == Wheels{speed, -speed, -speed, speed},
              "Wheel test right reverses the lateral signs");
        Check(chassis::CardinalWheelTargets(8, -10, speed) == Wheels{speed, -speed, -speed, speed},
              "Wheel test ignores the weaker stick axis");
        Check(chassis::CardinalWheelTargets(10, 10, speed) == Wheels{speed, speed, speed, speed},
              "Wheel test resolves a tie to the forward axis");
        Check(chassis::CardinalWheelTargets(0, 0, speed) == Wheels{},
              "Wheel test neutral requests all zero speeds");
    }

    void Sbus()
    {
        std::array<std::uint16_t, rc::sbus::kChannelCount> channels{};
        channels.fill(1024U);
        channels[0] = 172U;
        channels[1] = 1811U;
        channels[8] = 600U;
        channels[15] = 1800U;
        const auto bytes = MakeSbusFrame(channels);

        rc::sbus::Frame decoded{};
        Check(rc::sbus::DecodeFrame(bytes.data(), bytes.size(), decoded), "SBUS frame decodes");
        Check(decoded.channels == channels, "all sixteen packed SBUS channels decode");

        rc::sbus::StreamParser parser;
        std::array<std::uint8_t, 3> noise{0xAAU, 0x55U, 0x7EU};
        Check(parser.Push(noise.data(), noise.size(), decoded) == 0U, "stream parser ignores preamble noise");
        Check(parser.Push(bytes.data(), 12U, decoded) == 0U, "stream parser retains a partial frame");
        Check(parser.Push(bytes.data() + 12U, bytes.size() - 12U, decoded) == 1U,
              "stream parser completes a frame split across DMA callbacks");
        Check(decoded.channels == channels, "stream parser publishes the decoded frame");

        auto invalid = MakeSbusFrame(channels, rc::sbus::kFlagFailsafe);
        Check(!rc::sbus::DecodeFrame(invalid.data(), invalid.size(), decoded),
              "failsafe SBUS frames are rejected");
        invalid = MakeSbusFrame(channels, rc::sbus::kFlagFrameLost);
        Check(!rc::sbus::DecodeFrame(invalid.data(), invalid.size(), decoded),
              "frame-lost SBUS frames are rejected");
        invalid = bytes;
        invalid[24] = 0x01U;
        Check(!rc::sbus::DecodeFrame(invalid.data(), invalid.size(), decoded),
              "invalid SBUS frame end is rejected");
    }

    void EncoderTelemetry()
    {
        char line[256]{};
        serialTasks::AxisSnapshot axis{};
        axis.position_actual_deg = 12.5F;
        axis.encoder = {.raw = 8191U, .seen = true};
        const char* expected = "0.000,12.500,0.000,0.000,0.000,0.000,0.000,0.000,8191,1\n";
        Check(serialTasks::FormatAxisTelemetryLine(line, sizeof(line), axis, 0) == std::strlen(expected) &&
                  std::strcmp(line, expected) == 0, "Axis FireWater row includes the encoder count and seen flag");

        axis.encoder.seen = false;
        expected = "0.000,12.500,0.000,0.000,0.000,0.000,0.000,0.000,0,0\n";
        Check(serialTasks::FormatAxisTelemetryLine(line, sizeof(line), axis, 0) == std::strlen(expected) &&
                  std::strcmp(line, expected) == 0, "Axis FireWater row distinguishes missing feedback from a valid zero");

        const serialTasks::ImuTelemetrySample imu{
            .euler = {1, -2, 3, 4}, .gyro_dps = {10, 20, 30}, .euler_valid = true, .gyro_valid = false,
        };
        const char* upperImu = "1.000,-2.000,3.000,4.000,1\n";
        auto length = serialTasks::FormatImuTelemetryLine(line, sizeof(line), imu, false);
        Check(length == std::strlen(upperImu) && std::strcmp(line, upperImu) == 0,
              "Gimbal telemetry prints Euler data only");

        const char* lowerImu = "1.000,-2.000,3.000,4.000,1,0.000,0.000,0.000,0\n";
        length = serialTasks::FormatImuTelemetryLine(line, sizeof(line), imu, true);
        Check(length == std::strlen(lowerImu) && std::strcmp(line, lowerImu) == 0,
              "Chassis telemetry also prints gyro channels and zeroes stale data");

        char small[3]{};
        Check(serialTasks::FormatImuTelemetryLine(small, sizeof(small), imu, false) == 0,
              "IMU telemetry rejects a row that does not fit");
    }

    void Coupled()
    {
        // Two independent plants: gun inertia/drag coupled to a first-order rotating chassis.
        // These illustrative parameters test signs and coordination, not hardware tuning.
        constexpr float dt = 0.001F, inertia = 0.015F, drag = 0.04F;
        const LQI_Init_Config_s gains{
            .k_angle = 0.28F, .k_speed = 0.003F, .k_integral = 0.01F,
            .sample_period_s = dt, .output_min_a = -3, .output_max_a = 3,
            .integral_min_deg_s = 0, .integral_max_deg_s = 0};
        const std::array<chassis::WheelGeometry, 4> geometry{{
            {0.236F, 0.236F, -45, 0.072F, 50}, {0.236F, -0.236F, 45, 0.072F, 50},
            {-0.236F, 0.236F, 45, 0.072F, 50}, {-0.236F, -0.236F, -45, 0.072F, 50}}};

        chassis::WheelVelocityPlanner stationaryFollow;
        const chassis::MotionLimits followLimits{5.0F, 90.0F, 3.0F, 45.0F};
        Check(stationaryFollow.Configure(geometry, followLimits), "Configure stationary follow planner");
        std::array<float, chassis::kWheelCount> followWheels{};
        Near(chassis::TranslationStickScale(0.5F, false), 0.70F, 0.0001F, "Preserve half stick");
        Near(chassis::TranslationStickScale(1, false), 0.85F, 0.0001F, "Straight full stick");
        Near(chassis::TranslationStickScale(1.414F, false) * 1.414F, 0.85F, 0.0001F, "Diagonal limit");
        Near(chassis::TranslationStickScale(1, true), 0.70F, 0.0001F, "Spin keeps original speed");
        Near(chassis::StraightWeight(0, -60), 0, 0, "Residual yaw holds turn limit");
        Near(chassis::StraightWeight(37.5F, 0), 0.5F, 0.0001F, "Smooth turn transition");
        Near(chassis::StraightWeight(0, 0), 1, 0, "Straight acceleration enabled");
        Check(stationaryFollow.Update(1, 0, 0, 0.001F, followWheels, 1), "Accelerate straight");
        const float wheelFactor = std::cos(45 * angleMath::kDegToRad) / (0.072F * angleMath::kDegToRad);
        Near(followWheels[0], 0.0075F * wheelFactor, 0.001F, "Straight ramp is 7.5 m/s squared");
        Check(stationaryFollow.Update(-1, 0, 0, 0.001F, followWheels, 1), "Reverse stick");
        Near(followWheels[0], 0.0045F * wheelFactor, 0.001F, "Reversal uses configured base ramp");
        stationaryFollow.Reset();
        Check(stationaryFollow.Update(0.03F, 0, 0, 0.02F, followWheels), "Seed forward motion");
        const auto straight = followWheels;
        stationaryFollow.ReframeTranslation(90);
        Check(stationaryFollow.Update(0, -0.03F, 0, 0.001F, followWheels), "Keep ground heading after body turn");
        for (unsigned i = 0; i < 4; ++i)
            Near(followWheels[i], (i == 0 || i == 3) ? straight[i] : -straight[i], 0.001F,
                 "Body rotation must not consume ground acceleration budget");
        stationaryFollow.Reset();
        constexpr float requestedYaw = 10.0F;
        Check(stationaryFollow.Update(0.0F, 0.0F, requestedYaw, 0.25F, followWheels),
              "Reach the requested yaw rate during stationary follow");
        stationaryFollow.ResetTranslation();
        Check(stationaryFollow.Update(0.0F, 0.0F, 0.0F, dt, followWheels),
              "A missing heading target is a zero yaw request");
        float yawRate{};
        Check(stationaryFollow.EstimateYawRate(followWheels, yawRate),
              "Estimate yaw rate after the missing target");
        Near(yawRate, requestedYaw - followLimits.yaw_acceleration_dps2 * dt, 0.001F,
             "One missing target must not immediately stop rotation");
        Check(stationaryFollow.Update(0.0F, 0.0F, requestedYaw, dt, followWheels) &&
              stationaryFollow.EstimateYawRate(followWheels, yawRate), "Resume from the current yaw rate");
        Near(yawRate, requestedYaw, 0.001F, "A fresh target resumes without starting from zero");
        Check(stationaryFollow.Update(0.0F, 0.0F, 0.0F, 0.25F, followWheels) &&
              followWheels == std::array<float, chassis::kWheelCount>{},
              "A sustained missing target ramps to a complete stop");

        chassis::WheelVelocityPlanner dropoutPlanner;
        Check(dropoutPlanner.Configure(geometry, {5, 90, 3, 45}), "Configure wheel odometry with dropout support");
        std::array<float, chassis::kWheelCount> wheelDelta{};
        Check(dropoutPlanner.Update(0.01F, -0.012F, 5.0F, 1.0F, wheelDelta),
              "Generate wheel deltas containing translation and rotation");
        for (chassis::WheelMask mask : {0b1110, 0b1101, 0b1011, 0b0111, 0b1001, 0b0110})
        {
            auto onlineDelta = wheelDelta;
            for (unsigned i = 0; i < chassis::kWheelCount; ++i)
                if ((mask & (1U << i)) == 0U)
                    onlineDelta[i] = std::numeric_limits<float>::quiet_NaN();

            float yawDelta{};
            Check(dropoutPlanner.EstimateYawDelta(onlineDelta, yawDelta, mask),
                  "Three wheels or a diagonal pair are sufficient to estimate yaw");
            Near(yawDelta, 5.0F, 0.001F, "Missing wheel readings and translation do not change estimated yaw");
        }
        for (chassis::WheelMask mask : {0b0011, 0b0101, 0b1010, 0b1100, 0b0001, 0b0000})
        {
            float yawDelta{};
            Check(!dropoutPlanner.EstimateYawDelta(wheelDelta, yawDelta, mask),
                  "Adjacent pairs and single wheels cannot separate yaw from translation");
        }

        for (float initialRelative : {-55.0F, 55.0F})
            for (float motorSign : {-1.0F, 1.0F})
            {
                LQIController lqi;
                Check(lqi.Configure(gains), "Simulation uses real firmware LQI");
                gimbal::InertialYawTarget target;
                chassis::YawFollower follower;
                chassis::WheelVelocityPlanner planner;
                Check(planner.Configure(geometry, {5, 90, 3, 45}), "Simulation uses real wheel planner");
                std::array<float, 4> translationWheels{};
                Check(planner.Update(0.1F, -0.1F, 0.0F, dt, translationWheels), "Pure translation gives wheel targets");
                float translationYaw = 0.0F;
                Check(planner.EstimateYawDelta(translationWheels, translationYaw), "Pure translation projects to yaw");
                Near(translationYaw, 0.0F, 0.002F, "Pure translation does not turn the odometry heading");
                planner.Reset();
                float gun = 179, gunRate = 0, chassisAngle = gun - initialRelative, chassisRate = 0;
                float peakGunError = 0;
                for (int i = 0; i < 15000; ++i)
                {
                    target.Update(gun, 1, 0, 120, 30, dt);
                    const float logicalMotorTorque = motorSign * lqi.Update(target.Target(), gun, gunRate, dt);
                    const float physicalGunTorque = motorSign * logicalMotorTorque;
                    float chassisCommand = 0;
                    Check(follower.Update({}, angleMath::Wrap180(gun - chassisAngle), gunRate, chassisRate, dt,
                                          chassisCommand), "Coupled follow command valid");
                    std::array<float, 4> wheel{};
                    Check(planner.Update(0, 0, chassisCommand, dt, wheel), "Coupled kinematics valid");
                    for (float rate : wheel) Check(std::fabs(rate) <= 50.001F, "Coupled wheel speeds bounded");
                    // Recover executable chassis yaw from FL rolling constraint (pure rotation).
                    const float moment = -0.236F * std::cos(-45 * angleMath::kDegToRad) +
                                          0.236F * std::sin(-45 * angleMath::kDegToRad);
                    const float executableYaw = wheel[0] * 0.072F / moment;
                    float estimatedYaw = 0.0F;
                    Check(planner.EstimateYawDelta(wheel, estimatedYaw), "Wheel projection estimates chassis yaw");
                    Near(estimatedYaw, executableYaw, 0.002F, "Wheel projection recovers pure chassis rotation");
                    chassisRate += (executableYaw - chassisRate) * dt / 0.08F;
                    chassisAngle += chassisRate * dt;
                    const float gunAcceleration = (physicalGunTorque - drag *
                        (gunRate - chassisRate) * angleMath::kDegToRad) / inertia * angleMath::kRadToDeg;
                    gunRate += gunAcceleration * dt;
                    gun += gunRate * dt;
                    peakGunError = std::max(peakGunError, std::fabs(gun - 179));
                }
                Near(gun, 179, 0.05F, "Gun retains heading after chassis alignment");
                Check(peakGunError < 0.5F, "Gun remains stabilized throughout chassis rotation");
                Check(std::fabs(angleMath::Wrap180(gun - chassisAngle)) < 1.1F,
                      "Chassis aligns with actual gun within configured deadband");
            }
    }

    void AimPitchSysId()
    {
        using namespace gimbal::sysid;
        LQIController lqi;
        LADRCInstance ladrc;
        const LQI_Init_Config_s lqiCfg{
            .k_angle = 0.4F, .k_speed = 0.015F, .k_integral = 0.1F,
            .sample_period_s = 0.001F, .output_min_a = -3.0F, .output_max_a = 3.0F,
            .integral_min_deg_s = -10.0F, .integral_max_deg_s = 10.0F};
        Check(lqi.Configure(lqiCfg), "Configure aim pitch LQI");

        // MultiSine waveform stays bounded in [-1, 1] and nearly zero-mean.
        double waveSum = 0.0;
        for (int ms = 0; ms < 2300; ++ms)
        {
            const float v = MultiSineWaveform(static_cast<float>(ms) * 0.001F, 2.3F);
            Check(std::isfinite(v) && std::fabs(v) <= 1.0F, "MultiSine stays within [-1, 1]");
            waveSum += v;
        }
        Check(std::fabs(waveSum / 2300.0) < 0.05, "MultiSine excitation has near-zero DC bias");

        // Synthetic second-order plant with gravity + viscous drag: run MultiSine then LADRC StepTest.
        std::array<Sample, kTraceCapacity> trace{};
        Harness harness;
        Config  cfg{};
        cfg.request_seq           = 1U;
        cfg.mode                  = static_cast<std::uint32_t>(Mode::MultiSine);
        cfg.gravity_horizontal_nm = -0.45F;
        cfg.exc_amplitude_nm      = 0.6F;
        cfg.exc_duration_ms       = 2500U;
        cfg.omega_c_rad_s         = 22.0F;
        cfg.omega_o_rad_s         = 88.0F;
        cfg.b0                    = 1500.0F;
        cfg.disturbance_limit     = 4000.0F;

        constexpr float kPlantB0      = 1500.0F;
        constexpr float kPlantDamping = 4.0F;
        float angle = -937.0F, speed = 0.0F;
        StepResult res{};
        for (std::uint32_t t = 0U; t <= 2600U; ++t)
        {
            const float imuPitch = 3.0F + (angle + 937.0F);
            res = harness.Step(cfg, true, true, 0.0F, angle, speed, 0.0F, true, imuPitch,
                               t, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
            if (res.active)
            {
                const float gravity = -0.45F * std::cos(imuPitch * angleMath::kDegToRad);
                speed += (kPlantB0 * (res.torque_nm - gravity) - kPlantDamping * speed) * 0.001F;
                angle += speed * 0.001F;
            }
            if (res.just_finished) break;
        }
        Check(harness.CurrentStatus().phase == static_cast<std::uint32_t>(Phase::Done), "MultiSine finishes cleanly");
        Check(harness.CurrentStatus().sample_count == 2500U, "MultiSine captures all 2500 samples");
        Check(harness.CurrentStatus().max_abs_travel_deg < 10.0F, "MultiSine keeps travel bounded");

        // Verify LADRC StepTest settles accurately under unmodeled residual disturbance.
        cfg.request_seq           = 2U;
        cfg.mode                  = static_cast<std::uint32_t>(Mode::StepTest);
        cfg.use_ladrc             = 1U;
        cfg.step_deg              = 4.0F;
        cfg.step_hold_ms          = 1000U;
        cfg.gravity_horizontal_nm = -0.35F; // Intentional 0.1 Nm mismatch for ESO to reject.
        angle = 0.0F;
        speed = 0.0F;
        for (std::uint32_t t = 3000U; t <= 5500U; ++t)
        {
            const float imuPitch = 3.0F + angle;
            res = harness.Step(cfg, true, true, 0.0F, angle, speed, 0.0F, true, imuPitch,
                               t, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
            if (res.active)
            {
                const float trueGravity = -0.45F * std::cos(imuPitch * angleMath::kDegToRad);
                speed += (kPlantB0 * (res.torque_nm - trueGravity) - kPlantDamping * speed) * 0.001F;
                angle += speed * 0.001F;
            }
            if (res.just_finished) break;
        }
        Check(harness.CurrentStatus().phase == static_cast<std::uint32_t>(Phase::Done), "StepTest finishes cleanly");
        Near(trace[1299U].angle_deg, 4.0F, 0.15F, "LADRC tracks +4 deg step despite gravity mismatch");
        Near(trace[2299U].angle_deg, 0.0F, 0.15F, "LADRC returns to origin");

        // Verify stick / travel / safety abort guards.
        cfg.request_seq = 3U;
        res = harness.Step(cfg, true, true, 0.0F, 0.0F, 0.0F, 0.0F, true, 3.0F,
                           6000U, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
        Check(res.active, "StepTest starts when stationary");
        res = harness.Step(cfg, true, true, 0.1F, 0.0F, 0.0F, 0.0F, true, 3.0F,
                           6001U, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
        Check(!res.active && res.just_finished &&
              harness.CurrentStatus().abort_reason == static_cast<std::uint32_t>(AbortReason::Stick),
              "Stick movement aborts SysId immediately");

        cfg.request_seq = 4U;
        (void)harness.Step(cfg, true, true, 0.0F, 0.0F, 0.0F, 0.0F, true, 3.0F,
                           7000U, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
        res = harness.Step(cfg, true, true, 0.0F, 20.0F, 0.0F, 0.0F, true, 3.0F,
                           7001U, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
        Check(!res.active &&
              harness.CurrentStatus().abort_reason == static_cast<std::uint32_t>(AbortReason::Travel),
              "Excess travel aborts SysId immediately");

        // Verify full-range IMU-bounded GravityHold sweep logs 200 Hz samples cleanly across ±28 deg IMU pitch.
        cfg.request_seq           = 5U;
        cfg.mode                  = static_cast<std::uint32_t>(Mode::GravityHold);
        cfg.use_ladrc             = 1U;
        cfg.max_travel_deg        = 145.0F;
        cfg.gravity_horizontal_nm = -0.62F;
        cfg.gravity_level_deg     = 0.0F;
        angle = 0.0F;
        speed = 0.0F;
        for (std::uint32_t t = 8000U; t <= 20500U; ++t)
        {
            const float imuPitch = angle / 3.7F;
            res = harness.Step(cfg, true, true, 0.0F, angle, speed, 0.0F, true, imuPitch,
                               t, 0.001F, 3.0F, lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
            if (res.active)
            {
                const float trueGravity = -0.62F * std::cos(imuPitch * angleMath::kDegToRad);
                speed += (kPlantB0 * (res.torque_nm - trueGravity) - kPlantDamping * speed) * 0.001F;
                angle += speed * 0.001F;
            }
            if (res.just_finished) break;
        }
        Check(harness.CurrentStatus().phase == static_cast<std::uint32_t>(Phase::Done) &&
              harness.CurrentStatus().sample_count == 2400U,
              "Full-range GravityHold completes 12 s IMU sweep at 200 Hz");

        // Verify LADRC Tracking Differentiator (TD) bounds speed/accel and removes overshoot on 120 deg step.
        LADRCInstance tdLadrc;
        Check(tdLadrc.Configure(LADRC_Init_Config_s{
                  .omega_o_rad_s     = 54.0F,
                  .omega_c_rad_s     = 22.0F,
                  .b0                = 2400.0F,
                  .sample_period_s   = 0.001F,
                  .output_min        = -3.0F,
                  .output_max        = 3.0F,
                  .disturbance_limit = 3000.0F,
                  .td_max_speed      = 280.0F,
                  .td_max_accel      = 1600.0F,
              }),
              "TD LADRC configure succeeds");
        float simAngle = 0.0F;
        float simSpeed = 0.0F;
        float peakTdVel = 0.0F;
        float maxAngle = 0.0F;
        for (int i = 0; i < 1200; ++i)
        {
            const float u = tdLadrc.Update(120.0F, simAngle, 0.001F);
            peakTdVel = std::max(peakTdVel, std::fabs(tdLadrc.TrackingVelocity()));
            const float accel = 2400.0F * u;
            simSpeed += accel * 0.001F;
            simAngle += simSpeed * 0.001F;
            maxAngle = std::max(maxAngle, simAngle);
        }
        Check(peakTdVel <= 280.1F, "TD velocity respects configured td_max_speed");
        Near(simAngle, 120.0F, 0.25F, "TD LADRC settles cleanly on 120 deg motor step");
        Check(maxAngle <= 120.5F, "TD LADRC eliminates large-step overshoot");

        // Verify Mode::MultiStep executes -28 -> 0 -> +28 -> +10 -> -10 -> 0 IMU sequence cleanly with TD.
        cfg.request_seq        = 6U;
        cfg.mode               = static_cast<std::uint32_t>(Mode::MultiStep);
        cfg.use_ladrc          = 1U;
        cfg.apply_ladrc_config = 3U;
        cfg.omega_c_rad_s      = 22.0F;
        cfg.omega_o_rad_s      = 54.0F;
        cfg.b0                 = 603.0F;
        cfg.disturbance_limit  = 6030.0F;
        cfg.td_max_speed_dps   = 300.0F;
        cfg.td_max_accel_dps2  = 905.0F;
        cfg.max_travel_deg     = 35.0F;
        cfg.max_speed_dps      = 450.0F;
        cfg.step_deg           = 28.0F;
        cfg.step_hold_ms       = 1000U;
        cfg.multi_step_imu     = 1U;

        angle = 0.0F;
        speed = 0.0F;
        for (std::uint32_t t = 9000U; t <= 16000U; ++t)
        {
            const float imuDeg = angle;
            const auto res = harness.Step(cfg, true, true, 0.0F, angle, speed, 0.0F, true, imuDeg, t, 0.001F, 3.0F,
                                          lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
            if (res.active)
            {
                const float grav = gimbal::PitchGravityNm(cfg.gravity_horizontal_nm, cfg.gravity_level_deg, true,
                                                          imuDeg, cfg.gravity_sine_nm);
                const float netAccel = 603.0F * (res.torque_nm - grav) - 3.0F * speed;
                speed += netAccel * 0.001F;
                angle += speed * 0.001F;
            }
            if (res.just_finished) break;
        }
        Check(harness.CurrentStatus().phase == static_cast<std::uint32_t>(Phase::Done) &&
              harness.CurrentStatus().sample_count == 1500U,
              "MultiStep executes 6-segment IMU step sequence with TD");

        // Verify BrakingStopTarget stops a manual ramp monotonically without pullback/reversal.
        LADRCInstance brakeLadrc;
        Check(brakeLadrc.Configure({
                  .omega_o_rad_s     = 64.0F,
                  .omega_c_rad_s     = 36.0F,
                  .b0                = 2400.0F,
                  .sample_period_s   = 0.001F,
                  .output_min        = -3.0F,
                  .output_max        = 3.0F,
                  .disturbance_limit = 7200.0F,
                  .td_max_speed      = 1300.0F,
                  .td_max_accel      = 3600.0F,
              }),
              "Configure LADRC for stick-release braking test");
        float brakeAngle = 0.0F, brakeSpeed = 0.0F, rampTarget = 0.0F;
        for (int i = 0; i < 200; ++i)
        {
            rampTarget += 400.0F * 0.001F;
            const float u = brakeLadrc.Update(rampTarget, brakeAngle, 0.001F);
            brakeSpeed += (2400.0F * u - 3.0F * brakeSpeed) * 0.001F;
            brakeAngle += brakeSpeed * 0.001F;
        }
        const float stopTarget = brakeLadrc.BrakingStopTarget();
        Check(stopTarget > brakeLadrc.TrackingTarget() + 10.0F, "BrakingStopTarget leads current TD position");
        float minTdVel = 1e9F;
        float maxTdPos = brakeLadrc.TrackingTarget();
        for (int i = 0; i < 400; ++i)
        {
            const float u = brakeLadrc.Update(stopTarget, brakeAngle, 0.001F);
            brakeSpeed += (2400.0F * u - 3.0F * brakeSpeed) * 0.001F;
            brakeAngle += brakeSpeed * 0.001F;
            minTdVel = std::min(minTdVel, brakeLadrc.TrackingVelocity());
            maxTdPos = std::max(maxTdPos, brakeLadrc.TrackingTarget());
        }
        Check(minTdVel >= -1.0F, "Smooth braking stop does not reverse TD velocity");
        Check(maxTdPos <= stopTarget + 0.25F, "Smooth braking stop does not overshoot stopTarget");
        Near(brakeAngle, stopTarget, 0.25F, "Plant settles cleanly at BrakingStopTarget");

        // Verify releasing from a prolonged large hand deflection (-80 deg motor) does not slingshot past 0 deg.
        LADRCInstance holdLadrc;
        Check(holdLadrc.Configure({
                  .omega_o_rad_s     = 64.0F,
                  .omega_c_rad_s     = 36.0F,
                  .b0                = 2400.0F,
                  .sample_period_s   = 0.001F,
                  .output_min        = -10.0F,
                  .output_max        = 10.0F,
                  .disturbance_limit = 24000.0F,
                  .td_max_speed      = 1300.0F,
                  .td_max_accel      = 3600.0F,
              }),
              "Configure LADRC for prolonged external push release test");
        float pushAngle = 0.0F, pushSpeed = 0.0F;
        // Initialize at 0 deg, then hold externally deflected at -80 deg motor for 1.5 s.
        (void)holdLadrc.Update(0.0F, 0.0F, 0.001F);
        float holdTorque = 0.0F;
        for (int i = 0; i < 1500; ++i)
        {
            pushAngle  = -80.0F;
            pushSpeed  = 0.0F;
            holdTorque = holdLadrc.Update(0.0F, pushAngle, 0.001F);
        }
        Near(holdTorque, 10.0F, 0.01F, "Prolonged external push saturates full holding torque");

        // Release external push and verify bounded return speed and small overshoot (with MIT kd = 0.45).
        constexpr float kMitKdNmPerDps = 0.45F * 0.01745329252F;
        float maxOvershootDeg = -1e9F;
        float peakReturnDps   = 0.0F;
        for (int i = 0; i < 1000; ++i)
        {
            const float u = holdLadrc.Update(0.0F, pushAngle, 0.001F);
            const float netTorque = u - kMitKdNmPerDps * pushSpeed;
            pushSpeed += (2400.0F * netTorque - 3.0F * pushSpeed) * 0.001F;
            pushAngle += pushSpeed * 0.001F;
            maxOvershootDeg = std::max(maxOvershootDeg, pushAngle);
            peakReturnDps   = std::max(peakReturnDps, pushSpeed);
        }
        Check(peakReturnDps < 600.0F, "Release from prolonged push keeps return speed bounded");
        Check(maxOvershootDeg < 10.0F, "Release from -80 deg push does not slingshot past initial target");
        Near(pushAngle, 0.0F, 0.25F, "Release from prolonged push settles cleanly at 0 deg");

        // Verify ESO-aware MIT Kd damping + tuned b0=5000 rejects a 6 Nm shock without rebound or 23.7 Hz flutter.
        LADRCInstance shockLadrc;
        Check(shockLadrc.Configure({
                  .omega_o_rad_s     = 100.0F,
                  .omega_c_rad_s     = 95.0F,
                  .b0                = 5000.0F,
                  .sample_period_s   = 0.001F,
                  .output_min        = -10.0F,
                  .output_max        = 10.0F,
                  .disturbance_limit = 6000.0F,
                  .td_max_speed      = 330.0F,
                  .td_max_accel      = 4000.0F,
              }),
              "Configure AimPitch b0=5000 LADRC for shock test");
        constexpr float kNewMitKdPerDps = 1.25F * 0.01745329252F;
        float shockDeg = 0.0F, shockDps = 0.0F, minAfterPeak = 1e9F;
        for (int ms = 0; ms < 600; ++ms)
        {
            const float u = shockLadrc.Update(0.0F, shockDeg, 0.001F, 0.0F, 0.0F, kNewMitKdPerDps, shockDps);
            const float dExt = (ms >= 50 && ms < 80) ? 6.0F : 0.0F;
            const float netTq = std::clamp(u - kNewMitKdPerDps * shockDps, -10.0F, 10.0F) + dExt + 0.35F;
            shockDps += 5300.0F * netTq * 0.001F;
            shockDeg += shockDps * 0.001F;
            if (ms > 100)
                minAfterPeak = std::min(minAfterPeak, shockDeg);
        }
        Check(minAfterPeak > -0.10F, "ESO-aware MIT Kd eliminates negative rebound after 6 Nm shock");
        Near(shockDeg, 0.0F, 0.02F, "ESO rejects 0.35 Nm steady bias with zero tail oscillation");

        // Verify InertialYawRateResolver uses ZYX A2 gyro rate and falls back safely if polarity mismatches.
        gimbal::InertialYawRateResolver yawResolver;
        const float tiltedRate = yawResolver.Resolve(true, 10U, 0.0F, 30.0F, 0.0F, 86.60254F, 98.0F, 1.0F);
        Near(tiltedRate, 100.0F, 0.05F, "ZYX world yaw rate divides body Z rate by cos(30 deg)");
        for (std::uint32_t tick = 20U; tick < 24U; ++tick)
            (void)yawResolver.Resolve(true, tick, 0.0F, 0.0F, 0.0F, -60.0F, 60.0F, 1.0F);
        Check(yawResolver.GyroRejected(), "Sustained opposite-polarity A2 gyro latches safe fallback");
        Near(yawResolver.Resolve(true, 30U, 0.0F, 0.0F, 0.0F, -60.0F, 42.0F, 1.0F), 42.0F, 1e-4F,
             "Latched fallback returns A3 Euler rate");

        // Verify InertialYawTarget stick acceleration shaping ramps smoothly without step jumps.
        gimbal::InertialYawTarget shapedYaw;
        Check(shapedYaw.Update(10.0F, 1U, 0.0F, 360.0F, 45.0F, 0.001F, 2600.0F), "Anchor shaped yaw target");
        Check(shapedYaw.Update(10.0F, 1U, 1.0F, 360.0F, 45.0F, 0.001F, 2600.0F), "First full-stick tick");
        Near(shapedYaw.Rate(), 2.6F, 0.01F, "First millisecond ramps rate by 2.6 dps instead of 360 dps step");
        for (int ms = 0; ms < 160; ++ms)
            (void)shapedYaw.Update(shapedYaw.Target(), 1U, 1.0F, 360.0F, 45.0F, 0.001F, 2600.0F);
        Near(shapedYaw.Rate(), 360.0F, 0.01F, "Ramp reaches full 360 dps within ~140 ms");
        (void)shapedYaw.Update(shapedYaw.Target(), 1U, 0.0F, 360.0F, 45.0F, 0.001F, 2600.0F);
        Near(shapedYaw.Rate(), 0.0F, 1e-4F, "Stick release immediately clears target rate feedforward");


    }

    void SineTracking()
    {
        // 1. Verify soft-start sine generator has zero initial velocity and exact steady-state derivatives.
        const auto s0 = gimbal::sine::EvaluateSineReference(0.0F, 10.0F, 2.0F, 0.25F);
        Near(s0.pos_deg, 0.0F, 1e-4F, "Sine reference starts at 0 deg");
        Near(s0.vel_dps, 0.0F, 1e-4F, "Sine reference starts with zero velocity");
        const auto sSteady = gimbal::sine::EvaluateSineReference(0.5F, 10.0F, 2.0F, 0.25F);
        Near(sSteady.pos_deg, 0.0F, 0.01F, "2 Hz sine crosses zero at 0.5 s");
        Near(sSteady.vel_dps, 10.0F * gimbal::sine::kTwoPi * 2.0F, 0.1F, "2 Hz sine steady velocity matches A*w");

        // 2. Verify VisionTargetInterpolator smoothly interpolates 100 Hz (angle, speed) packets & ±180 wrap.
        gimbal::sine::VisionTargetInterpolator interp;
        float maxInterpErr = 0.0F;
        for (std::uint32_t ms = 0U; ms < 1500U; ++ms)
        {
            const float t = static_cast<float>(ms) * 0.001F;
            const auto exact = gimbal::sine::EvaluateSineReference(t, 10.0F, 2.0F, 0.0F);
            if (ms % 10U == 0U)
                interp.PushPacket(exact.pos_deg, exact.vel_dps, 0.01F);
            const auto pt = interp.Sample(0.001F, false);
            if (ms >= 100U)
                maxInterpErr = std::max(maxInterpErr, std::fabs(pt.pos_deg - exact.pos_deg));
        }
        Check(maxInterpErr < 0.2F, "100 Hz vision interpolator tracks 2 Hz +-10 deg sine within 0.2 deg");

        gimbal::sine::VisionTargetInterpolator wrapInterp;
        wrapInterp.PushPacket(179.5F, 100.0F, 0.01F);
        const auto wrapped = wrapInterp.Sample(0.01F, true);
        Near(wrapped.pos_deg, -179.5F, 0.05F, "Vision interpolator wraps cleanly across +-180 deg seam");

        // 3. Verify MetricAccumulator recovers exact gain ratio and phase lag on a known delayed sine.
        gimbal::sine::MetricAccumulator acc;
        acc.Reset(2.0F, 0.25F);
        for (std::uint32_t ms = 0U; ms < 2000U; ++ms)
        {
            const float t    = static_cast<float>(ms) * 0.001F;
            const float ref  = 10.0F * std::sin(gimbal::sine::kTwoPi * 2.0F * t);
            const float meas = 8.5F * std::sin(gimbal::sine::kTwoPi * 2.0F * (t - 0.020F));
            acc.Add(t, ref, meas);
        }
        const auto m = acc.Compute();
        Near(m.gain_ratio, 0.85F, 0.01F, "MetricAccumulator recovers exact 0.85 amplitude ratio");
        Near(m.phase_lag_ms, 20.0F, 0.2F, "MetricAccumulator recovers exact 20 ms phase lag");

        // 4. Verify AimPitchSysId Mode::SineTrack with feedforward beats TD-only on +-5 deg IMU @ 2.0 Hz.
        auto runPitchSine = [](std::uint32_t useFf, std::uint32_t sim100Hz)
        {
            LQIController lqi;
            Check(lqi.Configure({
                      .k_angle = 0.6F, .k_speed = 0.015F, .k_integral = 0.1F,
                      .sample_period_s = 0.001F, .output_min_a = -10.0F, .output_max_a = 10.0F,
                      .integral_min_deg_s = -10.0F, .integral_max_deg_s = 10.0F,
                  }),
                  "Configure aimpitch LQI");
            LADRCInstance ladrc;
            gimbal::sysid::Harness harness;
            gimbal::sysid::Config cfg{};
            cfg.request_seq           = 1U;
            cfg.mode                  = static_cast<std::uint32_t>(gimbal::sysid::Mode::SineTrack);
            cfg.use_ladrc             = 1U;
            cfg.apply_ladrc_config    = 1U;
            cfg.omega_c_rad_s         = 36.0F;
            cfg.omega_o_rad_s         = 64.0F;
            cfg.b0                    = 603.0F;
            cfg.disturbance_limit     = 6030.0F;
            cfg.td_max_speed_dps      = 330.0F;
            cfg.td_max_accel_dps2     = 905.0F;
            cfg.mit_kd                = 0.45F;
            cfg.gravity_horizontal_nm = -0.60F;
            cfg.gravity_sine_nm       = 0.36F;
            cfg.max_travel_deg        = 20.0F;
            cfg.max_speed_dps         = 300.0F;
            cfg.sine_amp_deg          = 5.0F;
            cfg.sine_freq_hz          = 2.0F;
            cfg.sine_duration_ms      = 2000U;
            cfg.sine_in_imu           = 1U;
            cfg.sine_use_feedforward  = useFf;
            cfg.sine_simulate_100hz   = sim100Hz;
            cfg.sine_accel_scale      = 1.0F;
            cfg.sine_coulomb_nm       = 0.0F;
            cfg.sine_viscous_nm_per_dps = 0.0F;

            std::array<gimbal::sysid::Sample, 2100U> trace{};
            float angle = 0.0F, speed = 0.0F;
            constexpr float kMitKdNmPerDps = 0.45F * 0.01745329252F;
            for (std::uint32_t t = 0U; t <= 2050U; ++t)
            {
                const float imuDeg = angle;
                const auto res = harness.Step(
                    cfg, true, true, 0.0F, angle, speed, 0.0F, true, imuDeg, t, 0.001F, 10.0F,
                    lqi, ladrc, trace.data(), static_cast<std::uint32_t>(trace.size()));
                if (res.active)
                {
                    const float grav = gimbal::PitchGravityNm(cfg.gravity_horizontal_nm, 0.0F, true,
                                                              imuDeg, cfg.gravity_sine_nm);
                    const float mitDamp = kMitKdNmPerDps * (res.target_vel_dps - speed);
                    const float netTorque = res.torque_nm + mitDamp - grav;
                    speed += (603.0F * netTorque - 3.0F * speed) * 0.001F;
                    angle += speed * 0.001F;
                }
                if (res.just_finished) break;
            }
            return harness.CurrentStatus();
        };

        const auto pitchTdOnly = runPitchSine(0U, 0U);
        const auto pitchFf1k   = runPitchSine(1U, 0U);
        const auto pitchFf100  = runPitchSine(1U, 1U);
        Check(pitchFf1k.phase == static_cast<std::uint32_t>(gimbal::sysid::Phase::Done),
              "AimPitch SineTrack 1kHz FF completes cleanly");
        Check(pitchFf100.phase == static_cast<std::uint32_t>(gimbal::sysid::Phase::Done),
              "AimPitch SineTrack 100Hz FF completes cleanly");
        Check(pitchFf1k.sine_rms_err_deg < 0.25F && std::fabs(pitchFf1k.sine_phase_lag_ms) < 5.0F,
              "AimPitch LADRC+FF tracks +-5 deg IMU @ 2 Hz with low RMS error and < 5 ms lag");
        Check(pitchFf1k.sine_rms_err_deg < pitchTdOnly.sine_rms_err_deg * 0.5F,
              "AimPitch trajectory feedforward significantly reduces sine error vs TD-only");
        Check(pitchFf100.sine_rms_err_deg < 0.35F && std::fabs(pitchFf100.sine_phase_lag_ms) < 5.0F,
              "AimPitch 100Hz vision interpolator maintains < 5 ms lag at 2 Hz");

        // 5. Verify YawSineSysId MultiSine + SineTrack (LQI+FF and LADRC+FF, 1kHz and 100Hz).
        LQIController yawLqi;
        Check(yawLqi.Configure({
                  .k_angle = 0.60F, .k_speed = 0.020F, .k_integral = 0.1F,
                  .sample_period_s = 0.001F, .output_min_a = -10.0F, .output_max_a = 10.0F,
                  .integral_min_deg_s = 0.0F, .integral_max_deg_s = 0.0F,
              }),
              "Configure yaw LQI");
        LADRCInstance yawLadrc;
        gimbal::yaw_sysid::Harness yawHarness;
        std::array<gimbal::yaw_sysid::Sample, 2100U> yawTrace{};

        gimbal::yaw_sysid::Config yawCfg{};
        yawCfg.request_seq      = 1U;
        yawCfg.mode             = static_cast<std::uint32_t>(gimbal::yaw_sysid::Mode::MultiSine);
        yawCfg.exc_duration_ms  = 600U;
        float yawAngle = 0.0F, yawSpeed = 0.0F;
        for (std::uint32_t t = 0U; t <= 650U; ++t)
        {
            const auto res = yawHarness.Step(
                yawCfg, true, true, 0.0F, yawAngle, yawSpeed, 0.0F, t, 0.001F, 10.0F,
                yawLqi, yawLadrc, yawTrace.data(), static_cast<std::uint32_t>(yawTrace.size()));
            if (res.active)
            {
                yawSpeed += (400.0F * res.torque_nm - 1.5F * yawSpeed) * 0.001F;
                yawAngle += yawSpeed * 0.001F;
            }
            if (res.just_finished) break;
        }
        Check(yawHarness.CurrentStatus().phase == static_cast<std::uint32_t>(gimbal::yaw_sysid::Phase::Done) &&
              yawHarness.CurrentStatus().sample_count == 600U,
              "Yaw MultiSine excitation completes and records samples");

        auto runYawSine = [&](std::uint32_t seq, std::uint32_t useLadrc, std::uint32_t sim100Hz)
        {
            gimbal::yaw_sysid::Config c{};
            c.request_seq             = seq;
            c.mode                    = static_cast<std::uint32_t>(gimbal::yaw_sysid::Mode::SineTrack);
            c.use_ladrc               = useLadrc;
            c.apply_ladrc_config      = seq;
            c.omega_c_rad_s           = 24.0F;
            c.omega_o_rad_s           = 60.0F;
            c.b0                      = 400.0F;
            c.disturbance_limit       = 4000.0F;
            c.mit_kd                  = 0.0F;
            c.max_travel_deg          = 35.0F;
            c.max_speed_dps           = 450.0F;
            c.sine_amp_deg            = 10.0F;
            c.sine_freq_hz            = 2.0F;
            c.sine_duration_ms        = 2000U;
            c.sine_use_feedforward    = 1U;
            c.sine_simulate_100hz     = sim100Hz;
            c.sine_inertia_nm_per_dps2 = 0.0F;
            c.sine_coulomb_nm         = 0.0F;
            c.sine_viscous_nm_per_dps = 0.00375F; // 1.5 / 400 matches plant viscous drag.

            float a = 0.0F, v = 0.0F;
            for (std::uint32_t t = 1000U; t <= 3050U; ++t)
            {
                const auto res = yawHarness.Step(
                    c, true, true, 0.0F, a, v, 0.0F, t, 0.001F, 10.0F,
                    yawLqi, yawLadrc, yawTrace.data(), static_cast<std::uint32_t>(yawTrace.size()));
                if (res.active)
                {
                    v += (400.0F * res.torque_nm - 1.5F * v) * 0.001F;
                    a += v * 0.001F;
                }
                if (res.just_finished) break;
            }
            return yawHarness.CurrentStatus();
        };

        const auto yawLqiRes     = runYawSine(2U, 0U, 0U);
        const auto yawLadrc1k    = runYawSine(3U, 1U, 0U);
        const auto yawLadrc100Hz = runYawSine(4U, 1U, 1U);
        Check(yawLqiRes.phase == static_cast<std::uint32_t>(gimbal::yaw_sysid::Phase::Done) &&
              yawLqiRes.sine_rms_err_deg < 0.25F && std::fabs(yawLqiRes.sine_phase_lag_ms) < 4.0F,
              "Yaw LQI+FF tracks +-10 deg @ 2 Hz sine with < 0.25 deg RMS and < 4 ms lag");
        Check(yawLadrc1k.phase == static_cast<std::uint32_t>(gimbal::yaw_sysid::Phase::Done) &&
              yawLadrc1k.sine_rms_err_deg < 0.25F && std::fabs(yawLadrc1k.sine_phase_lag_ms) < 4.0F,
              "Yaw LADRC+FF tracks +-10 deg @ 2 Hz sine with < 0.25 deg RMS and < 4 ms lag");
        Check(yawLadrc100Hz.phase == static_cast<std::uint32_t>(gimbal::yaw_sysid::Phase::Done) &&
              yawLadrc100Hz.sine_rms_err_deg < 0.45F && std::fabs(yawLadrc100Hz.sine_phase_lag_ms) < 5.0F,
              "Yaw LADRC+FF with 100Hz vision interpolation maintains < 5 ms lag at 2 Hz");

        // Stick input immediately aborts Yaw SineTrack.
        yawCfg.request_seq = 5U;
        yawCfg.mode        = static_cast<std::uint32_t>(gimbal::yaw_sysid::Mode::SineTrack);
        (void)yawHarness.Step(yawCfg, true, true, 0.2F, 0.0F, 0.0F, 0.0F, 5000U, 0.001F, 10.0F,
                              yawLqi, yawLadrc, yawTrace.data(), static_cast<std::uint32_t>(yawTrace.size()));
        Check(yawHarness.CurrentStatus().phase == static_cast<std::uint32_t>(gimbal::yaw_sysid::Phase::Aborted) &&
              yawHarness.CurrentStatus().abort_reason == static_cast<std::uint32_t>(gimbal::yaw_sysid::AbortReason::Stick),
              "Stick input immediately aborts Yaw SineTrack");
    }
}

int main(int argc, char** argv)
{
    Check(argc == 2, "Pass a test suite name");
    if (std::strcmp(argv[1], "estimator") == 0) Estimator();
    else if (std::strcmp(argv[1], "target") == 0) Target();
    else if (std::strcmp(argv[1], "follow") == 0) Follow();
    else if (std::strcmp(argv[1], "freshness") == 0) Freshness();
    else if (std::strcmp(argv[1], "feeder_continuous") == 0) FeederContinuous();
    else if (std::strcmp(argv[1], "remote") == 0) Remote();
    else if (std::strcmp(argv[1], "coupled") == 0) Coupled();
    else if (std::strcmp(argv[1], "cardinal") == 0) CardinalWheelTest();
    else if (std::strcmp(argv[1], "wheel_feedforward") == 0) WheelCurrentFeedforward();
    else if (std::strcmp(argv[1], "sbus") == 0) Sbus();
    else if (std::strcmp(argv[1], "examen") == 0) Examen();
    else if (std::strcmp(argv[1], "platform_pitch") == 0) PlatformPitch();
    else if (std::strcmp(argv[1], "encoder_telemetry") == 0) EncoderTelemetry();
    else if (std::strcmp(argv[1], "aim_pitch_sysid") == 0) AimPitchSysId();
    else if (std::strcmp(argv[1], "sine_tracking") == 0) SineTracking();
    else Check(false, "Unknown test suite");
    std::printf("%s passed\n", argv[1]);
}
