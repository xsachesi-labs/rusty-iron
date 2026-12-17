#![no_std]
#![no_main]

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use board_hs02a::display::panic_flash_red_screen;
use board_hs02a::watchdog::emergency_heater_cutoff;
use cortex_m::asm;

#[cfg(feature = "swd")]
use defmt_rtt as _;

#[cfg(feature = "swd")]
defmt::timestamp!("{=u32:ms}", crate::now_ms());

const ALLOW_HEATER: bool = !cfg!(any(feature = "stage-safe", feature = "stage-sensors"));
const WATCHDOG_MISS_LIMIT: u8 = 8;
const MAX_FLASH_FAIL_RETRIES: u8 = 3;
const AUTO_ROT_NONE: u8 = 0;
const AUTO_ROT_RIGHT: u8 = 1;
const AUTO_ROT_LEFT: u8 = 2;
static NOW_MS: AtomicU32 = AtomicU32::new(0);
static AUTO_ROTATION: AtomicU8 = AtomicU8::new(AUTO_ROT_NONE);
static PID_HEARTBEAT: AtomicBool = AtomicBool::new(false);
static UI_HEARTBEAT: AtomicBool = AtomicBool::new(false);

// Relocate SCB.VTOR to 0x0800_5800 and scrub bootloader NVIC/AIRCR/SysTick state before RAM init
// or RTIC IRQ setup runs.
#[expect(
    unsafe_code,
    reason = "__pre_init must sanitize SCB/NVIC/SysTick state before RAM init and RTIC main"
)]
mod pre_init {
    core::arch::global_asm!(
        ".section .text.__pre_init, \"ax\"",
        ".global __pre_init",
        ".thumb_func",
        "__pre_init:",
        "cpsid i",
        "ldr r0, =0xE000ED08", // SCB.VTOR
        "ldr r1, =0x08005800",
        "str r1, [r0]",
        "ldr r0, =0xE000ED0C", // SCB.AIRCR (VECTKEY=0x05FA, PRIGROUP=0)
        "ldr r1, =0x05FA0000",
        "str r1, [r0]",
        "movs r1, #0",
        "msr basepri, r1",
        "ldr r0, =0xE000E010", // SYST.CSR = 0 (stop bootloader SysTick)
        "str r1, [r0]",
        "ldr r0, =0xE000ED04", // SCB.ICSR (clear PENDSTCLR | PENDSVCLR)
        "ldr r1, =0x0A000000",
        "str r1, [r0]",
        "ldr r0, =0xE000E180", // NVIC.ICER[0..3]
        "ldr r2, =0xE000E280", // NVIC.ICPR[0..3]
        "mvn r1, #0",
        "str r1, [r0, #0]",
        "str r1, [r0, #4]",
        "str r1, [r0, #8]",
        "str r1, [r0, #12]",
        "str r1, [r2, #0]",
        "str r1, [r2, #4]",
        "str r1, [r2, #8]",
        "str r1, [r2, #12]",
        "dsb sy",
        "isb sy",
        "bx lr",
    );
}

#[inline]
fn now_ms() -> u32 {
    NOW_MS.load(Ordering::Relaxed)
}

fn halt_on_fatal_fault() -> ! {
    cortex_m::interrupt::disable();
    emergency_heater_cutoff();
    panic_flash_red_screen();
    loop {
        #[cfg(feature = "swd")]
        asm::bkpt();
        #[cfg(not(feature = "swd"))]
        asm::wfi();
    }
}

#[rtic::app(device = n32l403_pac, peripherals = true)]
mod app {
    use core::sync::atomic::Ordering;

    use board_hs02a::adc::{
        enable_current_watchdog, handle_adc_irq, init_adc_and_dma, last_injected_tip_burst,
        regular_handle_temp_sum_x8, regular_shunt_samples, regular_vbus_sum_x8,
        run_synchronized_resistance_probe,
    };
    use board_hs02a::clocks::{delay_ms, init_silicon_and_clocks, init_systick};
    use board_hs02a::display::St7735Display;
    use board_hs02a::feedback::{Hs02aFeedback, tick_button_backlight_pwm};
    use board_hs02a::flash::N32FlashStorage;
    use board_hs02a::gpio::{init_gpio, read_buttons};
    use board_hs02a::i2c_kxtj3::SoftI2cKxtj3;
    use board_hs02a::timers::{
        FlashHeaterGuard, clear_hardware_short, handle_tim4_irq, init_tim1, init_tim2, init_tim4,
        is_flash_busy, is_hardware_short_latched, set_backlight, set_pending_heater_pwm,
    };
    use board_hs02a::watchdog::{emergency_heater_cutoff, feed_iwdg, init_iwdg};
    use cortex_m::peripheral::NVIC;
    use iron_core::controller::{ControlInput, IronController};
    use iron_core::hardware::{
        Accelerometer, BoardFeedback, C245_SPEC, DisplaySink, SettingsStorage, StatusLed,
        StorageError,
    };
    use iron_core::input::{Hs02aInputMapper, InputMapper, UiAction};
    use iron_core::motion::OrientationMode;
    use iron_core::settings::{BRIGHTNESS_STEP, MAX_BRIGHTNESS, MIN_BRIGHTNESS, PingPongJournal};
    use iron_core::thermo::FactoryCal;
    use iron_core::view::{BringUpView, DebugPage, ScreenView};
    use iron_ui_160x80::UiRenderer;
    use n32l403_pac::Interrupt;
    use rtic::Mutex as _;

    use crate::{
        ALLOW_HEATER, AUTO_ROT_LEFT, AUTO_ROT_NONE, AUTO_ROT_RIGHT, AUTO_ROTATION,
        MAX_FLASH_FAIL_RETRIES, NOW_MS, PID_HEARTBEAT, UI_HEARTBEAT, WATCHDOG_MISS_LIMIT,
        halt_on_fatal_fault, now_ms,
    };

    pub struct StageBringUpState {
        pub brightness: u8,
        pub button_light: u8,
        pub led_toggle: bool,
        pub debug_page: DebugPage,
    }

    #[shared]
    struct Shared {
        controller: IronController,
    }

    #[local]
    struct Local {
        imu: SoftI2cKxtj3,
        input: Hs02aInputMapper,
        ui: UiRenderer,
        display: St7735Display,
        feedback: Hs02aFeedback,
        flash: N32FlashStorage,
        journal: PingPongJournal,
        imu_div: u8,
        ui_div: u8,
        missed_ui_ticks: u8,
        missed_pid_ticks: u8,
        flash_fail_streak: u8,
        stage: StageBringUpState,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut core = cx.core;
        let dp = cx.device;

        // 1. N32L403 silicon tuning + 64 MHz PLL clock tree.
        init_silicon_and_clocks(&dp.rcc, &dp.flash, &dp.pwr);

        // 2. Reset and zero TIM1/TIM2 before GPIO attaches PA8/PD14/PA15 alternate functions.
        init_tim1(&dp.rcc, &dp.tim1, ALLOW_HEATER);
        init_tim2(&dp.rcc, &dp.tim2);
        set_backlight(0);

        // 3. GPIO pins (PA8 stays GPIO Out_PP low in stage-safe and stage-sensors).
        init_gpio(
            &dp.rcc,
            &dp.exti,
            &dp.gpioa,
            &dp.gpiob,
            &dp.gpiod,
            ALLOW_HEATER,
        );

        // 4. SPI1 + ST7735S LCD (busy-wait ~380 ms while IRQs are still masked, before starting IWDG).
        let mut display = St7735Display::init(&dp.rcc, &dp.spi1);

        // 5. Enable IWDG (~640-800 ms, disabled under `swd`).
        init_iwdg(&dp.iwdg);
        feed_iwdg();

        // 6. DMA1 Ch1 + ADC + TIM4 20 Hz trigger + KXTJ3 IMU (skipped in stage-safe so LCD
        // bring-up cannot block on ADC calibration or I2C).
        let mut imu = SoftI2cKxtj3::new();
        let accel_present = if cfg!(feature = "stage-safe") {
            false
        } else {
            init_adc_and_dma(&dp.rcc, &dp.dma, &dp.adc);
            init_tim4(&dp.rcc, &dp.tim4);
            let found = imu.detect_and_init();
            delay_ms(25);
            feed_iwdg();
            found
        };

        // 8. Load factory calibration (0x0801F800) and ping-pong settings (0x0801E800 / 0x0801F000).
        let flash = N32FlashStorage::new();
        let factory_cal = flash
            .read_factory_cal()
            .map_or_else(FactoryCal::default, FactoryCal::decode);
        let mut journal = PingPongJournal::new();
        let loaded = journal.load(&flash);

        let mut controller = IronController::new(
            C245_SPEC,
            loaded.settings,
            factory_cal,
            loaded.was_reset,
            accel_present,
            journal.generation(),
        );
        if cfg!(feature = "power-cap-20w") {
            controller.set_power_cap_w10(Some(200));
        }

        if loaded.settings.orientation_mode == OrientationMode::Left {
            display.set_rotation(true);
        } else if loaded.settings.orientation_mode == OrientationMode::Auto
            && accel_present
            && let Some(sample) = imu.read_sample()
            && let Some(left) = controller.step_imu(0, sample)
        {
            display.set_rotation(left);
        }

        // 9. Start 1 kHz SysTick (HCLK = 64 MHz, reload = 63_999).
        init_systick(&mut core.SYST);
        feed_iwdg();

        #[cfg(feature = "swd")]
        defmt::info!(
            "hs02a init ok: allow_heater={} factory_cal={} imu={} gen={}",
            ALLOW_HEATER,
            factory_cal.valid,
            accel_present,
            journal.generation()
        );

        let mut input = Hs02aInputMapper::new();
        if read_buttons().any() {
            input.wait_for_release();
        }

        let stage = StageBringUpState {
            brightness: MAX_BRIGHTNESS,
            button_light: 5,
            led_toggle: false,
            debug_page: DebugPage::LiveSensors,
        };

        (
            Shared { controller },
            Local {
                imu,
                input,
                ui: UiRenderer::new(),
                display,
                feedback: Hs02aFeedback::new(),
                flash,
                journal,
                imu_div: 0,
                ui_div: 0,
                missed_ui_ticks: 0,
                missed_pid_ticks: 0,
                flash_fail_streak: 0,
                stage,
            },
        )
    }

    #[idle]
    fn idle(_cx: idle::Context) -> ! {
        loop {
            cortex_m::asm::wfi();
        }
    }

    #[task(binds = ADC, priority = 6)]
    fn adc_irq(_cx: adc_irq::Context) {
        if handle_adc_irq() {
            NVIC::pend(Interrupt::EXTI0);
        }
    }

    #[task(binds = TIM4, priority = 5)]
    fn tim4_irq(_cx: tim4_irq::Context) {
        handle_tim4_irq(ALLOW_HEATER);
    }

    #[task(binds = SysTick, priority = 4, local = [imu_div, ui_div])]
    fn systick_irq(cx: systick_irq::Context) {
        NOW_MS.fetch_add(1, Ordering::Relaxed);
        tick_button_backlight_pwm();

        *cx.local.imu_div += 1;
        if *cx.local.imu_div >= 50 {
            *cx.local.imu_div = 0;
            NVIC::pend(Interrupt::EXTI1);
        }

        *cx.local.ui_div += 1;
        if *cx.local.ui_div >= 40 {
            *cx.local.ui_div = 0;
            NVIC::pend(Interrupt::EXTI2);
        }
    }

    /// Software-pended 20 Hz PID and thermal safety control task (triggered by ADC injected EOC).
    #[task(binds = EXTI0, priority = 3, shared = [controller], local = [missed_ui_ticks])]
    fn pid_task(mut cx: pid_task::Context) {
        let input = ControlInput {
            now_ms: now_ms(),
            tip_burst: last_injected_tip_burst(),
            vbus_sum_x8: regular_vbus_sum_x8(),
            handle_temp_sum_x8: regular_handle_temp_sum_x8(),
            shunt_samples: regular_shunt_samples(),
            hardware_short_latched: is_hardware_short_latched(),
        };

        let out = cx.shared.controller.lock(|ctrl| ctrl.step_control(input));

        if out.clear_hardware_short {
            clear_hardware_short();
            enable_current_watchdog();
        }

        if ALLOW_HEATER && !is_flash_busy() {
            if out.request_resistance_probe {
                set_pending_heater_pwm(0);
                if let Some(raw) = run_synchronized_resistance_probe() {
                    let is_short = cx.shared.controller.lock(|ctrl| {
                        ctrl.apply_resistance_probe(raw);
                        ctrl.is_tip_shorted()
                    });
                    if !is_short {
                        enable_current_watchdog();
                    }
                } else if !is_hardware_short_latched()
                    && !cx.shared.controller.lock(|ctrl| ctrl.is_tip_shorted())
                {
                    enable_current_watchdog();
                }
            } else {
                set_pending_heater_pwm(out.pwm_duty);
            }
        } else {
            set_pending_heater_pwm(0);
        }

        PID_HEARTBEAT.store(true, Ordering::Release);
        if UI_HEARTBEAT.swap(false, Ordering::AcqRel) {
            *cx.local.missed_ui_ticks = 0;
        } else {
            *cx.local.missed_ui_ticks = cx.local.missed_ui_ticks.saturating_add(1);
        }
        if *cx.local.missed_ui_ticks <= WATCHDOG_MISS_LIMIT {
            feed_iwdg();
        } else {
            set_pending_heater_pwm(0);
            emergency_heater_cutoff();
        }
    }

    /// Software-pended 20 Hz accelerometer polling and motion/orientation filter task.
    #[task(binds = EXTI1, priority = 2, shared = [controller], local = [imu])]
    fn imu_task(mut cx: imu_task::Context) {
        let Some(sample) = cx.local.imu.read_sample() else {
            return;
        };
        let ts = now_ms();
        let rot = cx.shared.controller.lock(|ctrl| ctrl.step_imu(ts, sample));
        if let Some(left) = rot {
            let encoded = if left { AUTO_ROT_LEFT } else { AUTO_ROT_RIGHT };
            AUTO_ROTATION.store(encoded, Ordering::Release);
        }
    }

    /// Software-pended 25 Hz button scan, UI state machine, deferred flash save, and LCD flush.
    #[task(
        binds = EXTI2,
        priority = 1,
        shared = [controller],
        local = [
            input,
            ui,
            display,
            feedback,
            flash,
            journal,
            missed_pid_ticks,
            flash_fail_streak,
            stage,
        ]
    )]
    fn ui_task(mut cx: ui_task::Context) {
        let ts = now_ms();
        let buttons = read_buttons();
        UI_HEARTBEAT.store(true, Ordering::Release);

        if cfg!(feature = "stage-safe") {
            run_stage_safe(&mut cx, ts, buttons);
            feed_iwdg();
            return;
        }

        if PID_HEARTBEAT.swap(false, Ordering::AcqRel) {
            *cx.local.missed_pid_ticks = 0;
        } else {
            *cx.local.missed_pid_ticks = cx.local.missed_pid_ticks.saturating_add(1);
            if *cx.local.missed_pid_ticks > WATCHDOG_MISS_LIMIT {
                set_pending_heater_pwm(0);
                halt_on_fatal_fault();
            }
        }

        if cfg!(feature = "stage-sensors") {
            run_stage_sensors(&mut cx, ts, buttons);
            return;
        }

        let swap = cx
            .shared
            .controller
            .lock(|ctrl| ctrl.should_swap_step_keys());
        let action = cx.local.input.map(ts, buttons, swap);
        let ok_held = cx.local.input.is_ok_held();
        let any_held = buttons.any();

        let (out, save_snapshot) = cx.shared.controller.lock(|ctrl| {
            let ui_out = ctrl.step_ui(ts, action, ok_held, any_held);
            let snapshot = if ui_out.flush_settings_now && ctrl.is_heater_idle() {
                Some(ctrl.settings)
            } else {
                None
            };
            (ui_out, snapshot)
        });

        if out.wait_button_release {
            cx.local.input.wait_for_release();
        }

        if let Some(settings_to_save) = save_snapshot
            && let Some(_heater_guard) = FlashHeaterGuard::try_acquire()
        {
            match cx.local.journal.save(cx.local.flash, &settings_to_save) {
                Ok(written) => {
                    *cx.local.flash_fail_streak = 0;
                    let gen_num = cx.local.journal.generation();
                    cx.shared.controller.lock(|ctrl| {
                        ctrl.mark_settings_flushed();
                        if written {
                            ctrl.set_settings_generation(gen_num);
                        }
                    });
                }
                Err(StorageError::HeaterActive) => {}
                Err(_) => {
                    *cx.local.flash_fail_streak = cx.local.flash_fail_streak.saturating_add(1);
                    if *cx.local.flash_fail_streak >= MAX_FLASH_FAIL_RETRIES {
                        *cx.local.flash_fail_streak = 0;
                        cx.shared
                            .controller
                            .lock(IronController::mark_settings_flushed);
                    }
                }
            }
        }

        if let Some(fixed_left) = out.rotation_left_handed {
            if cx.local.display.apply_rotation(fixed_left) {
                cx.local.ui.invalidate();
            }
        } else {
            let pending = AUTO_ROTATION.swap(AUTO_ROT_NONE, Ordering::AcqRel);
            if pending != AUTO_ROT_NONE && cx.local.display.apply_rotation(pending == AUTO_ROT_LEFT)
            {
                cx.local.ui.invalidate();
            }
        }

        cx.local.feedback.set_status_led(out.status_led, ts);
        cx.local.feedback.set_button_backlight(out.button_light);
        cx.local.feedback.set_buzzer(out.buzzer_on);

        if out.display_enabled {
            cx.local.ui.render(&out.screen, cx.local.display, false);
            reveal_display(cx.local.display, cx.local.feedback, out.display_brightness);
        } else {
            cx.local.feedback.set_display_brightness(0);
            let _ = cx.local.display.set_display_enabled(false);
        }
    }

    fn reveal_display(display: &mut St7735Display, feedback: &mut Hs02aFeedback, brightness: u8) {
        if display.set_display_enabled(true) {
            // Keep backlight dark for one 40 ms tick after DISPON so the IPS glass completes
            // two full 60 Hz scans of the clean frame before illuminating.
            feedback.set_display_brightness(0);
        } else {
            feedback.set_display_brightness(brightness);
        }
    }

    fn run_stage_safe(
        cx: &mut ui_task::Context<'_>,
        ts: u32,
        buttons: iron_core::input::PhysicalButtons,
    ) {
        let action = cx.local.input.map(ts, buttons, false);
        match action {
            UiAction::StepUp | UiAction::StepUpRepeat => {
                cx.local.stage.brightness = cx
                    .local
                    .stage
                    .brightness
                    .saturating_add(BRIGHTNESS_STEP)
                    .min(MAX_BRIGHTNESS);
            }
            UiAction::StepDown | UiAction::StepDownRepeat => {
                cx.local.stage.brightness = cx
                    .local
                    .stage
                    .brightness
                    .saturating_sub(BRIGHTNESS_STEP)
                    .max(MIN_BRIGHTNESS);
            }
            UiAction::Confirm => {
                cx.local.stage.button_light = (cx.local.stage.button_light + 1) % 11;
                cx.local.stage.led_toggle = !cx.local.stage.led_toggle;
            }
            _ => {}
        }

        let (vbus_x10, handle_cx10) = cx
            .shared
            .controller
            .lock(|ctrl| (ctrl.vbus_x10(), ctrl.handle_temp_cx10()));
        let lvl = (cx.local.stage.brightness.saturating_sub(MIN_BRIGHTNESS) / BRIGHTNESS_STEP + 1)
            .min(10);
        let view = ScreenView::BringUp(BringUpView {
            title: "STAGE 0 SAFE",
            uptime_sec: ts / 1_000,
            buttons_mask: buttons.mask(),
            brightness_level: lvl,
            button_light: cx.local.stage.button_light,
            vbus_x10,
            tip_raw_12: last_injected_tip_burst()[0],
            handle_cx10,
        });
        cx.local.ui.render(&view, cx.local.display, false);
        reveal_display(
            cx.local.display,
            cx.local.feedback,
            cx.local.stage.brightness,
        );
        cx.local
            .feedback
            .set_button_backlight(cx.local.stage.button_light);
        cx.local.feedback.set_status_led(
            if cx.local.stage.led_toggle {
                StatusLed::Hot
            } else {
                StatusLed::Heating
            },
            ts,
        );
    }

    fn run_stage_sensors(
        cx: &mut ui_task::Context<'_>,
        ts: u32,
        buttons: iron_core::input::PhysicalButtons,
    ) {
        let action = cx.local.input.map(ts, buttons, false);
        match action {
            UiAction::StepDown | UiAction::Confirm => {
                cx.local.stage.debug_page = cx.local.stage.debug_page.next();
            }
            UiAction::StepUp => {
                cx.local.stage.debug_page = cx.local.stage.debug_page.prev();
            }
            UiAction::Back => {
                // Verify ping-pong settings flash roundtrip on long OK while heater stays off.
                let mut snap = cx.shared.controller.lock(|ctrl| ctrl.settings);
                snap.button_light = (snap.button_light + 1) % 11;
                if cx.local.journal.save(cx.local.flash, &snap).is_ok() {
                    let gen_num = cx.local.journal.generation();
                    cx.shared.controller.lock(|ctrl| {
                        ctrl.settings = snap;
                        ctrl.set_settings_generation(gen_num);
                    });
                }
            }
            _ => {}
        }

        let pending_rot = AUTO_ROTATION.swap(AUTO_ROT_NONE, Ordering::AcqRel);
        if pending_rot != AUTO_ROT_NONE
            && cx
                .local
                .display
                .apply_rotation(pending_rot == AUTO_ROT_LEFT)
        {
            cx.local.ui.invalidate();
        }

        let (view, brightness, button_light) = cx.shared.controller.lock(|ctrl| {
            (
                ScreenView::Debug(ctrl.debug_view(ts, cx.local.stage.debug_page)),
                ctrl.settings.display_brightness,
                ctrl.settings.button_light,
            )
        });
        cx.local.ui.render(&view, cx.local.display, false);
        reveal_display(cx.local.display, cx.local.feedback, brightness);
        cx.local.feedback.set_button_backlight(button_light);
    }
}

#[expect(
    unsafe_code,
    reason = "Cortex-M HardFault and DefaultHandler exception vector entries"
)]
mod fault {
    use cortex_m_rt::{ExceptionFrame, exception};

    use crate::halt_on_fatal_fault;

    #[exception]
    unsafe fn HardFault(ef: &ExceptionFrame) -> ! {
        board_hs02a::watchdog::emergency_heater_cutoff();
        #[cfg(feature = "swd")]
        defmt::error!("HardFault pc={=u32:#x} lr={=u32:#x}", ef.pc(), ef.lr());
        #[cfg(not(feature = "swd"))]
        let _ = ef;
        halt_on_fatal_fault();
    }

    #[exception]
    unsafe fn DefaultHandler(irqn: i16) {
        board_hs02a::watchdog::emergency_heater_cutoff();
        #[cfg(feature = "swd")]
        defmt::error!("DefaultHandler irqn={=i16}", irqn);
        #[cfg(not(feature = "swd"))]
        let _ = irqn;
        halt_on_fatal_fault();
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    emergency_heater_cutoff();
    #[cfg(feature = "swd")]
    defmt::error!("panic: {}", defmt::Display2Format(info));
    #[cfg(not(feature = "swd"))]
    let _ = info;
    halt_on_fatal_fault();
}
