//! Closed-loop two-node thermal plant and end-to-end lifecycle integration tests.

use iron_core::controller::{ControlInput, IronController};
use iron_core::hardware::{
    AccelSample, C245_SPEC, FactoryCalRaw, ResistanceProbeRaw, SettingsStorage, StorageError,
};
use iron_core::input::{Hs02aInputMapper, InputMapper, PhysicalButtons, UiAction};
use iron_core::safety::RunawayFault;
use iron_core::settings::{PAGE_SIZE, PingPongJournal, Settings};
use iron_core::thermo::FactoryCal;
use iron_core::view::{HomeTipStatus, ScreenView, SolderingView, WarningKind};

const FACTORY_CAL: FactoryCal = FactoryCal {
    valid: true,
    count_140: 250,
    count_240: 450,
    count_340: 650,
};

struct TwoNodeCartridge {
    heater_c: f64,
    sensor_c: f64,
    ambient_c: f64,
    heater_mass_j_per_k: f64,
    sensor_lag_s: f64,
    loss_w_per_k: f64,
    vbus_v: f64,
    resistance_ohm: f64,
}

impl TwoNodeCartridge {
    fn new_c245() -> Self {
        Self {
            heater_c: 25.0,
            sensor_c: 25.0,
            ambient_c: 25.0,
            heater_mass_j_per_k: 3.2,
            sensor_lag_s: 0.8,
            loss_w_per_k: 0.035,
            vbus_v: 20.0,
            resistance_ohm: 2.5,
        }
    }

    fn step(&mut self, pwm_duty: u8, dt_s: f64, extra_load_w: f64) {
        let max_power_w = (self.vbus_v * self.vbus_v / self.resistance_ohm) * (395.0 / 400.0);
        let applied_w = max_power_w * (f64::from(pwm_duty) / 127.0);
        let loss_w = self.loss_w_per_k * (self.heater_c - self.ambient_c);
        self.heater_c += ((applied_w - loss_w - extra_load_w) / self.heater_mass_j_per_k) * dt_s;
        self.heater_c = self.heater_c.max(self.ambient_c);
        self.sensor_c += ((self.heater_c - self.sensor_c) / self.sensor_lag_s) * dt_s;
    }

    fn tip_adc_count(&self) -> u16 {
        let t = self.sensor_c.max(25.0);
        let count = if t <= 140.0 {
            ((t - 25.0) * 250.0) / 115.0
        } else if t <= 240.0 {
            250.0 + (t - 140.0) * 2.0
        } else {
            450.0 + (t - 240.0) * 2.0
        };
        (count.round() as u16).min(3800)
    }

    fn vbus_sum_x8(&self) -> u16 {
        // vbus_x10 = (sum * 6) / 540 => sum = vbus_v * 900
        (self.vbus_v * 900.0).round() as u16
    }
}

fn make_sim_controller(settings: Settings) -> IronController {
    let mut ctrl = IronController::new(C245_SPEC, settings, FACTORY_CAL, false, true, 1);
    for tick in 0..8u32 {
        ctrl.step_control(ControlInput {
            now_ms: tick * 50,
            tip_burst: [0; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
    }
    let home = ctrl.step_ui(400, UiAction::None, false, false);
    assert!(matches!(home.screen, ScreenView::Home(_)));
    ctrl
}

fn step_closed_loop_tick(
    plant: &mut TwoNodeCartridge,
    ctrl: &mut IronController,
    duty: &mut u8,
    now_ms: u32,
    extra_load_w: f64,
    ok_held: bool,
) -> iron_core::controller::UiOutputs {
    plant.step(*duty, 0.05, extra_load_w);
    let adc = plant.tip_adc_count();
    let out = ctrl.step_control(ControlInput {
        now_ms,
        tip_burst: [adc; 4],
        vbus_sum_x8: plant.vbus_sum_x8(),
        handle_temp_sum_x8: 13_107,
        shunt_samples: [0; 8],
        hardware_short_latched: false,
    });
    if out.request_resistance_probe {
        ctrl.apply_resistance_probe(ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 2380,
            peak_adc: 2400,
            loaded_vbus_adc: 2250,
        });
    }
    *duty = out.pwm_duty;
    ctrl.step_ui(now_ms, UiAction::None, ok_held, ok_held)
}

#[test]
fn closed_loop_100w_heatup_hold_boost_and_joint_load_recovery() {
    let mut plant = TwoNodeCartridge::new_c245();
    let mut ctrl = make_sim_controller(Settings::defaults());
    let start = ctrl.step_ui(500, UiAction::Confirm, false, false);
    assert!(matches!(start.screen, ScreenView::Soldering(_)));

    let (mut max_sensor_c, mut beep_ticks, mut held_seen, mut duty) = (0.0f64, 0u32, false, 0u8);
    for step in 0..500u32 {
        let ui = step_closed_loop_tick(
            &mut plant,
            &mut ctrl,
            &mut duty,
            550 + step * 50,
            0.0,
            false,
        );
        assert!(matches!(ui.screen, ScreenView::Soldering(_)));
        beep_ticks += u32::from(ui.buzzer_on);
        held_seen |= matches!(
            ui.screen,
            ScreenView::Soldering(SolderingView { holding: true, .. })
        );
        max_sensor_c = max_sensor_c.max(plant.sensor_c);
    }
    assert!(
        max_sensor_c < 335.0,
        "overshoot too high: {max_sensor_c:.1} C"
    );
    assert!((318.0..=322.0).contains(&plant.sensor_c));
    assert!(held_seen);
    assert!((1..=10).contains(&beep_ticks));

    // Apply 25 W heavy solder-joint load for 2 s, then release for 8 s.
    let mut min_during_load = plant.sensor_c;
    for step in 0..200u32 {
        let load_w = if step < 40 { 25.0 } else { 0.0 };
        let ui = step_closed_loop_tick(
            &mut plant,
            &mut ctrl,
            &mut duty,
            25_550 + step * 50,
            load_w,
            false,
        );
        assert!(matches!(ui.screen, ScreenView::Soldering(_)));
        min_during_load = min_during_load.min(plant.sensor_c);
    }
    assert!(min_during_load > 295.0);
    assert!((318.0..=322.0).contains(&plant.sensor_c));

    // Engage boost (420 C) for 10 s via OK hold, then release.
    ctrl.step_ui(35_550, UiAction::Back, true, true);
    for step in 0..200u32 {
        let ui = step_closed_loop_tick(
            &mut plant,
            &mut ctrl,
            &mut duty,
            35_600 + step * 50,
            0.0,
            true,
        );
        assert!(matches!(
            ui.screen,
            ScreenView::Soldering(SolderingView {
                boost_active: true,
                ..
            })
        ));
    }
    assert!((415.0..=430.0).contains(&plant.sensor_c));
    let released = ctrl.step_ui(45_650, UiAction::None, false, false);
    assert!(matches!(
        released.screen,
        ScreenView::Soldering(SolderingView {
            boost_active: false,
            ..
        })
    ));
}

#[test]
fn closed_loop_20w_bringup_cap_heats_smoothly_without_false_runaway() {
    let mut plant = TwoNodeCartridge::new_c245();
    let mut ctrl = make_sim_controller(Settings {
        soldering_temp: 320,
        sleep_time: 0, // disable sleep during slow 20 W ramp
        ..Settings::defaults()
    });
    ctrl.set_power_cap_w10(Some(200)); // power-cap-20w bring-up profile

    ctrl.step_ui(500, UiAction::Confirm, false, false);
    let mut duty = 0u8;

    // 70 seconds at 20 W cap is ample to reach 320 C cleanly.
    for step in 0..1400u32 {
        let now_ms = 550 + step * 50;
        plant.step(duty, 0.05, 0.0);
        let adc = plant.tip_adc_count();
        let out = ctrl.step_control(ControlInput {
            now_ms,
            tip_burst: [adc; 4],
            vbus_sum_x8: plant.vbus_sum_x8(),
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        // 20 W out of ~158 W available must stay well below 25% duty.
        assert!(
            out.pwm_duty <= 20,
            "20 W cap exceeded: duty={}",
            out.pwm_duty
        );
        duty = out.pwm_duty;
        let ui = ctrl.step_ui(now_ms, UiAction::None, false, false);
        assert!(
            matches!(ui.screen, ScreenView::Soldering(_)),
            "false fault under 20 W cap at t={now_ms}ms (T={:.1}C): {:?}",
            plant.sensor_c,
            ui.screen
        );
    }
    assert!(
        (317.0..=323.0).contains(&plant.sensor_c),
        "20 W cap failed to settle at 320 C: {:.1} C",
        plant.sensor_c
    );
}

#[test]
fn stuck_mosfet_trips_uncommanded_rise_while_idle_on_home() {
    let mut plant = TwoNodeCartridge::new_c245();
    let mut ctrl = make_sim_controller(Settings::defaults());

    let mut tripped = false;
    for step in 0..120u32 {
        let now_ms = 500 + step * 50;
        // Hardware MOSFET failed shorted (100% duty) even though controller is on Home (0 W).
        plant.step(127, 0.05, 0.0);
        let adc = plant.tip_adc_count();
        let out = ctrl.step_control(ControlInput {
            now_ms,
            tip_burst: [adc; 4],
            vbus_sum_x8: plant.vbus_sum_x8(),
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(out.pwm_duty, 0);
        let ui = ctrl.step_ui(now_ms, UiAction::None, false, false);
        if matches!(
            ui.screen,
            ScreenView::Warning(WarningKind::ThermalRunaway(RunawayFault::UncommandedRise))
        ) {
            tripped = true;
            break;
        }
    }
    assert!(tripped, "stuck MOSFET did not trip UncommandedRise warning");
}

fn feed_probe_until_requested(
    ctrl: &mut IronController,
    start_ms: u32,
    raw: ResistanceProbeRaw,
) -> bool {
    for tick in 0..10u32 {
        let c = ctrl.step_control(ControlInput {
            now_ms: start_ms + tick * 50,
            tip_burst: [10; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        if c.request_resistance_probe {
            ctrl.apply_resistance_probe(raw);
            return true;
        }
    }
    false
}

#[test]
fn end_to_end_tip_swap_bounce_short_recovery_and_input_mapper() {
    let mut ctrl = make_sim_controller(Settings::defaults());
    let mut input = Hs02aInputMapper::new();
    let ok = PhysicalButtons {
        ok: true,
        ..Default::default()
    };
    let none = PhysicalButtons::default();

    let a1 = input.map(500, ok, ctrl.should_swap_step_keys());
    ctrl.step_ui(500, a1, input.is_ok_held(), ok.any());
    let a2 = input.map(540, none, ctrl.should_swap_step_keys());
    assert!(matches!(
        ctrl.step_ui(540, a2, input.is_ok_held(), none.any()).screen,
        ScreenView::Soldering(_)
    ));

    // 1-tick contact bounce cuts PWM instantly without leaving Soldering.
    let bounce = ctrl.step_control(ControlInput {
        now_ms: 550,
        tip_burst: [100, 100, 900, 100],
        vbus_sum_x8: 18_000,
        handle_temp_sum_x8: 13_107,
        shunt_samples: [0; 8],
        hardware_short_latched: false,
    });
    assert_eq!(bounce.pwm_duty, 0);
    assert!(matches!(
        ctrl.step_ui(580, UiAction::None, false, false).screen,
        ScreenView::Soldering(_)
    ));

    // Unplug tip for > 2 s -> latches NO TIP and exits Soldering to Home.
    for tick in 0..45u32 {
        let ts = 600 + tick * 50;
        let c = ctrl.step_control(ControlInput {
            now_ms: ts,
            tip_burst: [4095; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        assert_eq!(c.pwm_duty, 0);
        ctrl.step_ui(ts, UiAction::None, false, false);
    }
    let no_tip = ctrl.step_ui(2_900, UiAction::None, false, false);
    assert!(matches!(
        no_tip.screen,
        ScreenView::Home(h) if matches!(h.status, HomeTipStatus::NoTip { .. })
    ));

    // Re-insert shorted tip -> resistance probe latches Shorted.
    assert!(feed_probe_until_requested(
        &mut ctrl,
        3_000,
        ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 3950,
            peak_adc: 4000,
            loaded_vbus_adc: 1800,
        }
    ));
    let shorted = ctrl.step_ui(3_600, UiAction::None, false, false);
    assert!(matches!(
        shorted.screen,
        ScreenView::Home(h) if matches!(h.status, HomeTipStatus::Shorted)
    ));

    // Unplug shorted tip for 500 ms -> clears short latch.
    let cleared = (0..16u32).any(|tick| {
        ctrl.step_control(ControlInput {
            now_ms: 3_650 + tick * 50,
            tip_burst: [4095; 4],
            vbus_sum_x8: 18_000,
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        })
        .clear_hardware_short
    });
    assert!(cleared && !ctrl.is_tip_shorted());

    // Insert healthy 3.6 Ohm tip -> re-probes 36 and shows Ready.
    assert!(feed_probe_until_requested(
        &mut ctrl,
        4_600,
        ResistanceProbeRaw {
            off_adc: 0,
            on_adc: 1635,
            peak_adc: 1640,
            loaded_vbus_adc: 2227,
        }
    ));
    let ready = ctrl.step_ui(5_200, UiAction::None, false, false);
    assert!(matches!(
        ready.screen,
        ScreenView::Home(h) if matches!(h.status, HomeTipStatus::Ready { resistance_x10: 36, .. })
    ));
    let _ = ctrl.step_imu(
        5_250,
        AccelSample {
            x: 0,
            y: 0,
            z: 4096,
        },
    );
}

struct EnduranceFlash {
    pages: [[u8; PAGE_SIZE]; 2],
    erases: [u32; 2],
    fail_erase: bool,
    fail_write: bool,
}

impl EnduranceFlash {
    fn new() -> Self {
        Self {
            pages: [[0xFF; PAGE_SIZE]; 2],
            erases: [0; 2],
            fail_erase: false,
            fail_write: false,
        }
    }
}

impl SettingsStorage for EnduranceFlash {
    fn page_count(&self) -> usize {
        2
    }

    fn page_size(&self) -> usize {
        PAGE_SIZE
    }

    fn read_page(&self, page: usize, out: &mut [u8]) -> Result<(), StorageError> {
        out[..PAGE_SIZE].copy_from_slice(&self.pages[page]);
        Ok(())
    }

    fn erase_page(&mut self, page: usize) -> Result<(), StorageError> {
        if self.fail_erase {
            self.fail_erase = false;
            return Err(StorageError::EraseFailed);
        }
        self.pages[page].fill(0xFF);
        self.erases[page] += 1;
        Ok(())
    }

    fn write_slice(&mut self, page: usize, offset: usize, data: &[u8]) -> Result<(), StorageError> {
        if self.fail_write {
            self.fail_write = false;
            return Err(StorageError::ProgramFailed);
        }
        for (dst, &src) in self.pages[page][offset..offset + data.len()]
            .iter_mut()
            .zip(data.iter())
        {
            *dst &= src;
        }
        Ok(())
    }

    fn read_factory_cal(&self) -> Option<FactoryCalRaw> {
        None
    }
}

#[test]
fn ping_pong_journal_survives_100_saves_and_mid_rollover_faults() {
    let mut flash = EnduranceFlash::new();
    let mut journal = PingPongJournal::new();
    let mut cfg = journal.load(&flash).settings;
    let mut last_committed_temp = cfg.soldering_temp;

    for i in 0..100u16 {
        cfg.soldering_temp = 200 + (i % 200);
        if i == 32 {
            flash.fail_erase = true;
            assert_eq!(
                journal.save(&mut flash, &cfg),
                Err(StorageError::EraseFailed)
            );
            // Reboot recovery must return the last committed temp cleanly.
            let mut probe = PingPongJournal::new();
            assert_eq!(
                probe.load(&flash).settings.soldering_temp,
                last_committed_temp
            );
            continue;
        }
        if i == 48 {
            flash.fail_write = true;
            assert_eq!(
                journal.save(&mut flash, &cfg),
                Err(StorageError::ProgramFailed)
            );
            let mut probe = PingPongJournal::new();
            assert_eq!(
                probe.load(&flash).settings.soldering_temp,
                last_committed_temp
            );
            continue;
        }
        assert!(journal.save(&mut flash, &cfg).unwrap());
        last_committed_temp = cfg.soldering_temp;
    }

    // Both pages were wear-leveled evenly across ~6 rollovers.
    assert!(flash.erases[0] >= 3 && flash.erases[1] >= 3);
    let mut final_boot = PingPongJournal::new();
    let loaded = final_boot.load(&flash);
    assert!(!loaded.was_reset);
    assert_eq!(loaded.settings.soldering_temp, last_committed_temp);
}

#[test]
fn lagged_cartridge_coasting_and_low_power_5v_do_not_false_trip_runaway() {
    // 1. High-lag cartridge (mass=2.0, lag=1.5s) coasting to 320 C must not false-trip UncommandedRise.
    let mut lagged = TwoNodeCartridge {
        heater_mass_j_per_k: 2.0,
        sensor_lag_s: 1.5,
        loss_w_per_k: 0.03,
        ..TwoNodeCartridge::new_c245()
    };
    let mut ctrl = make_sim_controller(Settings {
        sleep_time: 0,
        keep_awake_pulse_w10: 0,
        ..Settings::defaults()
    });
    ctrl.step_ui(500, UiAction::Confirm, false, false);
    let mut duty = 0u8;
    for step in 0..400u32 {
        let ui = step_closed_loop_tick(
            &mut lagged,
            &mut ctrl,
            &mut duty,
            550 + step * 50,
            0.0,
            false,
        );
        assert!(
            matches!(ui.screen, ScreenView::Soldering(_)),
            "lagged cartridge tripped at step {step}: {:?}",
            ui.screen
        );
    }

    // 2. Low-voltage 5.2 V / 2.4 Ohm equilibrium (~289 C < 320 C) must not false-trip HeatingStalled.
    let mut low_v = TwoNodeCartridge {
        vbus_v: 5.2,
        resistance_ohm: 2.4,
        ..TwoNodeCartridge::new_c245()
    };
    let mut ctrl_5v = IronController::new(
        C245_SPEC,
        Settings {
            soldering_temp: 320,
            low_voltage_allowed: true,
            sleep_time: 0,
            keep_awake_pulse_w10: 0,
            ..Settings::defaults()
        },
        FACTORY_CAL,
        false,
        true,
        1,
    );
    for tick in 0..8u32 {
        let out = ctrl_5v.step_control(ControlInput {
            now_ms: tick * 50,
            tip_burst: [0; 4],
            vbus_sum_x8: low_v.vbus_sum_x8(),
            handle_temp_sum_x8: 13_107,
            shunt_samples: [0; 8],
            hardware_short_latched: false,
        });
        if out.request_resistance_probe {
            ctrl_5v.apply_resistance_probe(ResistanceProbeRaw {
                off_adc: 0,
                on_adc: 645,
                peak_adc: 650,
                loaded_vbus_adc: 585,
            });
        }
    }
    ctrl_5v.step_ui(400, UiAction::None, false, false);
    ctrl_5v.step_ui(2_500, UiAction::Confirm, false, false);
    let mut duty_5v = 0u8;
    for step in 0..3_600u32 {
        let ui = step_closed_loop_tick(
            &mut low_v,
            &mut ctrl_5v,
            &mut duty_5v,
            2_550 + step * 50,
            0.0,
            false,
        );
        assert!(
            matches!(ui.screen, ScreenView::Soldering(_)),
            "5.2 V USB equilibrium false-tripped at step {step} (T={:.1} C): {:?}",
            low_v.sensor_c,
            ui.screen
        );
    }
}
