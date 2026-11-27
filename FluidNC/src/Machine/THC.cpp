// Copyright (c) 2026 -  FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "THC.h"

#include "MachineConfig.h"  // config, Axes, Stepping
#include "../Stepper.h"     // coherent executing-segment speed and programmed feed
#include "../Limit.h"
#include "../State.h"
#include "../Logging.h"     // LogStream, log_*

#include <algorithm>
#include <cmath>

#ifdef __FLUIDNC
#    include <Arduino.h>    // analogReadMilliVolts
#    include <esp_timer.h>  // esp_timer_*
#endif

namespace Machine {

    // The high-rate timer that paces Z steps.  8 kHz (125 us) matches the original
    // Grbl_Esp32 plasma implementation and is the ceiling on the injected step rate.
    static const int   StepTimerHz = 8000;
    static const float MinRateHz   = 1.0f;

    // The pure decision functions (thcDecide, thcResolve, peckWaitState) live in
    // ThcPure.cpp so the native test build can link them without this file's
    // service-loop/ESP32-timer dependencies.

    // ------------------------------- lifecycle -------------------------------

    THC::~THC() {}

    void THC::group(Configuration::HandlerBase& handler) {
        handler.item("arc_voltage_pin", _arc_voltage_pin);
        handler.item("arc_ok_pin", _arc_ok_pin);
        handler.item("arc_voltage_scale", _arc_voltage_scale);
        handler.item("arc_voltage_offset", _arc_voltage_offset);
        handler.item("min_arc_voltage", _min_arc_voltage);
        handler.item("target_voltage", _default_target);
        handler.item("threshold_volts", _threshold_volts);
        handler.item("pid_p", _pid_p);
        handler.item("vad_threshold_pct", _vad_threshold_pct, 0, 100);
        handler.item("thc_engage_distance_mm", _thc_engage_distance_mm, 0.0f, 100.0f);
        handler.item("max_z_rate_mm_min", _max_z_rate_mm_min);
        handler.item("avg_samples", _avg_samples, 1, 16);
        handler.item("invert_z", _invert_z);
        handler.item("manual_comp_rate_mm_min", _manual_comp_rate_mm_min);
    }

    void THC::init() {
        if (_arc_voltage_pin.undefined()) {
            log_warn("THC: arc_voltage_pin not configured; THC inactive");
            return;
        }
        if (!Stepping::thcCanStep(Z_AXIS)) {
            log_error("THC: Z must use the 'timed' step engine with a motor assigned; THC inactive");
            return;
        }

        // The arc-voltage pin is read with the ADC; getNative validates ADC capability.
        // It is intentionally not setAttr'd as a digital input so the ADC driver owns it.
        (void)_arc_voltage_pin.getNative(Pin::Capabilities::ADC);
        if (_arc_ok_pin.defined()) {
            _arc_ok_pin.setAttr(Pin::Attr::Input);
        }

        float zStepsPerMm = (config->_axes && config->_axes->_axis[Z_AXIS]) ? config->_axes->_axis[Z_AXIS]->_stepsPerMm : 80.0f;
        _max_rate_hz      = (_max_z_rate_mm_min / 60.0f) * zStepsPerMm;
        if (_max_rate_hz > (float)StepTimerHz) {
            _max_rate_hz = (float)StepTimerHz;
        }
        _manual_steps_per_mm = zStepsPerMm;
        _manual_rate_limit_mm_min = _max_z_rate_mm_min;
        _manual_rate_hz.store(std::min((_manual_comp_rate_mm_min / 60.0f) * zStepsPerMm, float(StepTimerHz)));
        _target_volts.store(_default_target);

        log_info("THC: arc_voltage_pin:" << _arc_voltage_pin.name() << " arc_ok_pin:" << _arc_ok_pin.name()
                                         << " max Z rate:" << _max_z_rate_mm_min << "mm/min");

#ifdef __FLUIDNC
        esp_timer_create_args_t serviceArgs = {};
        serviceArgs.callback                = &THC::serviceTimerCb;
        serviceArgs.arg                     = this;
        serviceArgs.name                    = "thc_service";
        esp_timer_handle_t serviceHandle;
        if (esp_timer_create(&serviceArgs, &serviceHandle) == ESP_OK) {
            if (esp_timer_start_periodic(serviceHandle, 1000) == ESP_OK) {
                _service_timer = serviceHandle;
            } else {
                esp_timer_delete(serviceHandle);
            }
        }

        esp_timer_create_args_t stepArgs = {};
        stepArgs.callback                = &THC::stepTimerCb;
        stepArgs.arg                     = this;
        stepArgs.name                    = "thc_step";
        esp_timer_handle_t stepHandle;
        if (esp_timer_create(&stepArgs, &stepHandle) == ESP_OK) {
            if (esp_timer_start_periodic(stepHandle, 1000000 / StepTimerHz) == ESP_OK) {
                _step_timer = stepHandle;
            } else {
                esp_timer_delete(stepHandle);
            }
        }
#endif
    }

    bool THC::manualLeaseSupported() const {
#ifdef __FLUIDNC
        return _service_timer && _step_timer && _manual_rate_hz.load() > 0.0f;
#else
        return false;
#endif
    }

    void THC::setManualCompRate(float mmMin) {
        if (!manualLeaseSupported() || !std::isfinite(mmMin) || mmMin <= 0.0f ||
            !std::isfinite(_manual_rate_limit_mm_min) || _manual_rate_limit_mm_min <= 0.0f) return;
        const float bounded = std::min(mmMin, _manual_rate_limit_mm_min);
        _manual_rate_hz.store(std::min(bounded / 60.0f * _manual_steps_per_mm, float(StepTimerHz)));
    }

    void THC::manualLeaseStart(int direction) {
#ifdef __FLUIDNC
        if (manualLeaseSupported() && _ovr_mode.load() == (int)ThcOvrMode::Disabled) {
            _manual_dir.store(0);
            _manual_lease.start(direction, uint32_t(esp_timer_get_time() / 1000));
        }
#endif
    }

    void THC::manualLeaseRenew() {
#ifdef __FLUIDNC
        _manual_lease.renew(uint32_t(esp_timer_get_time() / 1000));
#endif
    }

    void THC::ovrCaptureArc() {
        if (!manualLeaseSupported() || _ovr_mode.load() != (int)ThcOvrMode::Disabled) {
            return;
        }
        const auto motion = Stepper::get_executing_motion();
        const float volts = std::round(_arc_volts.load());
        if (!motion.valid || !motion.cutting || !std::isfinite(volts) || volts <= _min_arc_voltage || volts <= 0 || volts > 300) {
            return;
        }
        manualCompStop();
        _ovr_volts.store(volts);
        _ovr_mode.store((int)ThcOvrMode::Override);
    }

    // ------------------------------ control loop ------------------------------

    void THC::service() {
        float v = 0.0f;
#ifdef __FLUIDNC
        pinnum_t gpio = _arc_voltage_pin.getNative(Pin::Capabilities::ADC);
        uint32_t mv   = analogReadMilliVolts((uint8_t)gpio);
        v             = (mv * 0.001f) * _arc_voltage_scale + _arc_voltage_offset;
        if (v < 0.0f) {
            v = 0.0f;
        }
#endif

        // Peak latch: max INSTANTANEOUS scaled voltage since the last resetPeak() (GCode calls it on
        // every user digital output ON — the torch fire). Deliberately the raw sample, NOT the moving
        // average below: a peck-mark transfer blip lasts only a few ms and averaging would pull it
        // under the host's verify threshold. Single writer (this 1 kHz loop); the GCode-context reset
        // can at worst race one sample, which is the idle floor at that instant — harmless.
        if (v > _peak_volts.load()) {
            _peak_volts.store(v);
        }

        // moving average
        _samples[_sample_idx] = v;
        _sample_idx           = (_sample_idx + 1) % _avg_samples;
        if (_sample_count < _avg_samples) {
            _sample_count++;
        }
        float sum = 0.0f;
        for (int i = 0; i < _sample_count; i++) {
            sum += _samples[i];
        }
        float avg = _sample_count ? (sum / _sample_count) : 0.0f;
        _arc_volts.store(avg);

        bool ok = _arc_ok_pin.defined() ? _arc_ok_pin.read() : false;
        _arc_ok.store(ok);

        int64_t now = 0;
#ifdef __FLUIDNC
        now = esp_timer_get_time();
#endif
        // Distance gate: accumulate path length traveled since the arc established. The torch
        // is stationary through the pierce dwell (realtime rate ~0), so distance only grows once
        // cutting motion resumes — pierce duration (which scales with thickness) drops out.
        const auto motion = Stepper::get_executing_motion();
        const float realtime = motion.valid && motion.cutting ? motion.rate : 0.0f;  // executed cut-path feed, mm/min
        if (ok && !_arc_ok_prev) {
            _arc_distance_mm = 0.0f;  // arc just rose — start measuring path length
            _last_service_us = now;
        }
        if (ok) {
            int64_t dt_us = now - _last_service_us;
            if (dt_us > 0) {
                _arc_distance_mm += (realtime / 60.0f) * (dt_us * 1e-6f);
            }
        }
        _last_service_us = now;
        _arc_ok_prev     = ok;
        bool stabilized  = ok && (_arc_distance_mm >= _thc_engage_distance_mm);

        // Hold immediately on a slow/invalid executing segment. Resume only once
        // the voltage average contains a full window of speed-qualified samples.
        // Parser feed and preparation-tail speed can both belong to future moves.
        const bool antidive = _velocity_gate.update(motion, _vad_threshold_pct, _avg_samples);

        // Manual compensation overrides the control loop: while a comp direction is held,
        // drive Z up/down at the manual rate regardless of arc voltage. GcodePilot switches
        // the override to Disabled before sending comp commands, so the loop is already idle.
        const bool leaseEligible = state_is(State::Cycle) && motion.valid && motion.cutting &&
                                   _ovr_mode.load() == (int)ThcOvrMode::Disabled;
        const int leased = _manual_lease.direction(uint32_t(now / 1000), leaseEligible);
        _leased_step = leased != 0;
        const int manual = _leased_step ? leased : _manual_dir.load();
        if (manual != 0) {
            int mdir = _invert_z ? -manual : manual;
            _step_dir.store(mdir);
            _step_rate_hz.store(_manual_rate_hz.load());
            _active.store(false);  // manual move, not an automatic correction
            return;
        }

        ThcResolved eff = thcResolve((ThcOvrMode)_ovr_mode.load(), _target_volts.load(), _ovr_volts.load(), _enabled.load());

        ThcInputs in;
        in.avg_volts       = avg;
        in.target_volts    = eff.target_volts;
        in.threshold_volts = _threshold_volts;
        in.min_volts       = _min_arc_voltage;
        in.enabled         = eff.armed;
        in.arc_ok          = ok;
        in.stabilized      = stabilized;
        in.antidive        = antidive;

        float     rate = 0.0f;
        ThcAction act  = thcDecide(in, _pid_p, MinRateHz, _max_rate_hz, rate);

        int dir = (act == ThcAction::Up) ? 1 : (act == ThcAction::Down ? -1 : 0);
        if (_invert_z) {
            dir = -dir;
        }
        _step_dir.store(dir);
        _step_rate_hz.store(rate);
        _active.store(act != ThcAction::Hold);
    }

    void THC::stepTick() {
        int dir = _step_dir.load();
        if (dir == 0) {
            return;
        }
        float rate = _step_rate_hz.load();
        if (rate <= 0.0f) {
            return;
        }
        _step_phase += rate / (float)StepTimerHz;
        if (_step_phase >= 1.0f) {
            _step_phase -= 1.0f;
            if (_step_phase > 1.0f) {
                _step_phase = 0.0f;  // rate exceeded the timer; never queue a backlog
            }
            if (_leased_step) {
#ifdef __FLUIDNC
                const int leased = _manual_lease.direction(uint32_t(esp_timer_get_time() / 1000), state_is(State::Cycle));
                if (!leased || dir != (_invert_z ? -leased : leased)) {
                    return;
                }
#endif
                auto z = config->_axes->_axis[Z_AXIS];
                if (z && z->_softLimits) {
                    const float next = (float(Stepping::getSteps(Z_AXIS)) + dir) / z->_stepsPerMm;
                    if ((dir > 0 && next > limitsMaxPosition(Z_AXIS)) ||
                        (dir < 0 && next < limitsMinPosition(Z_AXIS))) {
                        _manual_lease.stop();
                        return;
                    }
                }
            }
            Stepping::thcStep(Z_AXIS, dir > 0);
        }
    }

    // ------------------------------- reporting -------------------------------

    // |Arc:<voltage>,<arc_ok>,<active>,<target>,<enabled>,<ovrMode>,<peak>,<peckResult>,<peckLatencyMs>
    //   voltage  = measured arc volts; arc_ok = arc-OK input; active = currently correcting Z;
    //   target   = effective target volts (override volts when overriding, else M103 Q);
    //   enabled  = effective armed (0 when override mode is Disabled, else M101=1 / M102=0);
    //   ovrMode  = GcodePilot override mode (0 Gcode, 1 Override, 2 Disabled);
    //   peak     = max instantaneous volts since the last M62/M64 (peck-verify latch);
    //   peckResult    = last M104 outcome: -1 none yet this boot, 0 misfire, 1 fired;
    //   peckLatencyMs = last M104 relay-on -> voltage-crossing time (elapsed timeout on misfire).
    // target/enabled carry the *effective* values so the GcodePilot DRO follows naturally.
    // Fields are ADDITIVE ONLY — old hosts parse a prefix and ignore the rest.
    void THC::status_report(LogStream& msg) {
        ThcResolved eff =
            thcResolve((ThcOvrMode)_ovr_mode.load(), _target_volts.load(), _ovr_volts.load(), _enabled.load());
        msg << "|Arc:" << setprecision(1) << _arc_volts.load() << "," << (_arc_ok.load() ? 1 : 0) << ","
            << (_active.load() ? 1 : 0) << "," << setprecision(1) << eff.target_volts << "," << (eff.armed ? 1 : 0)
            << "," << _ovr_mode.load() << "," << setprecision(1) << _peak_volts.load() << "," << _last_peck_result.load()
            << "," << _last_peck_latency_ms.load();
        if (manualLeaseSupported()) {
            msg << "|TMS:" << setprecision(2) << (_manual_rate_hz.load() / _manual_steps_per_mm * 60.0f);
        }
    }

#ifdef __FLUIDNC
    void THC::serviceTimerCb(void* arg) {
        static_cast<THC*>(arg)->service();
    }
    void THC::stepTimerCb(void* arg) {
        static_cast<THC*>(arg)->stepTick();
    }
#endif
}
