#![no_std]
#![no_main]

mod config;
mod control;
mod rotation;
use config::*;
use control::Controller;
use core::cell::Cell;
use cortex_m::interrupt::{free, Mutex};

use acs_protocol::Decoder;
use defmt_rtt as _;
use panic_probe as _;

use embassy_executor::Spawner;
use embassy_stm32::adc::{Adc, AdcChannel, InterruptHandler, SampleTime};
use embassy_stm32::gpio::{Level, Output, Pin, Pull, Speed};
use embassy_stm32::interrupt::typelevel::{Interrupt, ADC1_2};
use embassy_stm32::mode::Async;
use embassy_stm32::pac::gpio::vals::{CnfIn, Mode};
use embassy_stm32::usart::{self, UartRx};
use embassy_stm32::{bind_interrupts, pac, peripherals};
use embassy_time::{with_deadline, Duration, Instant, Timer};
use rotation::RotationTracker;

// A fault suppresses commands for at least one full timeout, even if a good
// frame follows a corrupt one in the same DMA read.
static COMMAND: Mutex<Cell<Option<([f32; 3], Instant)>>> = Mutex::new(Cell::new(None));
static LAST_ERROR: Mutex<Cell<Option<Instant>>> = Mutex::new(Cell::new(None));

fn link_fault() {
    free(|cs| {
        COMMAND.borrow(cs).set(None);
        LAST_ERROR.borrow(cs).set(Some(Instant::now()));
    });
}

bind_interrupts!(struct Irqs {
    ADC1_2 => InterruptHandler<peripherals::ADC1>;
    USART1 => usart::InterruptHandler<peripherals::USART1>;
    USART2 => usart::InterruptHandler<peripherals::USART2>;
    USART3 => usart::InterruptHandler<peripherals::USART3>;
});

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let peripherals = embassy_stm32::init(Default::default());
    let mut outputs = [
        Some(peripherals.PB0.degrade()),
        Some(peripherals.PB1.degrade()),
        None,
        None,
        None,
        Some(peripherals.PB5.degrade()),
        Some(peripherals.PB6.degrade()),
        None,
        Some(peripherals.PB8.degrade()),
        Some(peripherals.PB9.degrade()),
        Some(peripherals.PB10.degrade()),
        None,
        Some(peripherals.PB12.degrade()),
        Some(peripherals.PB13.degrade()),
        Some(peripherals.PB14.degrade()),
        Some(peripherals.PB15.degrade()),
    ];
    let mut output =
        |index: usize| Output::new(outputs[index].take().unwrap(), Level::Low, Speed::Low);
    let mut health = output(HEALTH_PIN);
    let mut motors = MOTOR_PINS.map(|pins| pins.map(&mut output));
    let mut uart_config = usart::Config::default();
    uart_config.baudrate = UART_BAUD_RATE;
    uart_config.rx_pull = Pull::Up;
    let rx = match UART_RX_PIN {
        RxPin::PA10 => UartRx::new(
            peripherals.USART1,
            Irqs,
            peripherals.PA10,
            peripherals.DMA1_CH5,
            uart_config,
        ),
        RxPin::PB7 => UartRx::new(
            peripherals.USART1,
            Irqs,
            peripherals.PB7,
            peripherals.DMA1_CH5,
            uart_config,
        ),
        RxPin::PA3 => UartRx::new(
            peripherals.USART2,
            Irqs,
            peripherals.PA3,
            peripherals.DMA1_CH6,
            uart_config,
        ),
        RxPin::PB11 => UartRx::new(
            peripherals.USART3,
            Irqs,
            peripherals.PB11,
            peripherals.DMA1_CH3,
            uart_config,
        ),
    };
    match rx {
        Ok(rx) => {
            if let Err(e) = spawner.spawn(receive_imu(rx)) {
                defmt::error!(
                    "Failed to start IMU receiver: {:?}",
                    defmt::Debug2Format(&e)
                );
            }
        }
        Err(e) => defmt::error!("IMU UART configuration failed: {:?}", e),
    }

    let mut inputs = [
        Some(peripherals.PA0.degrade_adc()),
        Some(peripherals.PA1.degrade_adc()),
        Some(peripherals.PA2.degrade_adc()),
        None,
        Some(peripherals.PA4.degrade_adc()),
        Some(peripherals.PA5.degrade_adc()),
        Some(peripherals.PA6.degrade_adc()),
        Some(peripherals.PA7.degrade_adc()),
    ];
    let mut sensors = HALL_PINS.map(|p| inputs[p].take().unwrap());
    let mut adc = Adc::new(peripherals.ADC1);
    adc.set_sample_time(SampleTime::CYCLES239_5);
    ADC1_2::unpend();
    // SAFETY: Irqs binds ADC1_2 to the ADC1 handler, and ADC1 is initialized.
    unsafe { ADC1_2::enable() };

    let mut trackers: [Option<RotationTracker>; 3] = [None, None, None];
    let mut controllers = [Controller::default(); 3];
    let mut last_direction = [0.0; 3];
    let mut next_probe = Instant::now();
    let mut last = Instant::now();
    let mut latched = false;
    let timeout = Duration::from_millis(IMU_TIMEOUT_MS);
    loop {
        let start = Instant::now();
        let dt = (start - last).as_micros().max(1) as f32 * 1e-6;
        last = start;
        if start >= next_probe {
            // All bridge inputs are low between PWM periods.
            let mut up = [0u16; 3];
            for high in [true, false] {
                for pin in HALL_PINS {
                    pac::GPIOA.bsrr().write(|w| {
                        if high {
                            w.set_bs(pin, true)
                        } else {
                            w.set_br(pin, true)
                        }
                    });
                    hall_mode(pin, CnfIn::PULL);
                }
                Timer::after_micros(PROBE_SETTLE_US).await;
                for i in 0..3 {
                    hall_mode(HALL_PINS[i], CnfIn::ANALOG);
                    let value = adc.read(&mut sensors[i]).await;
                    if high {
                        up[i] = value;
                    } else if value.abs_diff(up[i]) > PROBE_MAX_DELTA {
                        defmt::error!("Hall bias test failed on axis {}", i);
                        latched = true;
                    }
                }
            }
            next_probe = start + Duration::from_millis(PROBE_INTERVAL_MS);
        }
        let mut positions = [0.0; 3];
        let mut raw = [0; 3];
        for i in 0..3 {
            raw[i] = adc.read(&mut sensors[i]).await;
            if raw[i] < 32 || raw[i] > 4063 {
                defmt::error!("Hall signal at rail on axis {}", i);
                latched = true;
            }
            let (lo, hi) = HALL_RANGE[i];
            let signal =
                (2.0 * (raw[i] as f32 - lo as f32) / (hi - lo) as f32 - 1.0).clamp(-1.0, 1.0);
            let polarity = if HALL_INVERTED[i] { -signal } else { signal };
            // At the reference pose the parallel component is cos(theta);
            // -cos(theta) rises on the positive-going half turn.
            let sine = match MOUNT[i] {
                Mount::Parallel => -polarity,
                Mount::Perpendicular => polarity,
            };
            positions[i] = trackers[i]
                .get_or_insert_with(|| RotationTracker::new(sine))
                .update(sine, last_direction[i]);
        }
        let command = free(|cs| {
            let now = Instant::now();
            COMMAND.borrow(cs).get().filter(|(_, t)| {
                now - *t < timeout
                    && LAST_ERROR
                        .borrow(cs)
                        .get()
                        .is_none_or(|e| now - e >= timeout)
            })
        });
        let mut duty = [0.0; 3];
        if let Some((angles, _)) = command {
            for i in 0..3 {
                match controllers[i].step(i, angles[i], positions[i], raw[i], dt, start.as_millis())
                {
                    Ok(value) => duty[i] = value,
                    Err(()) => {
                        defmt::error!("No movement on axis {}", i);
                        latched = true;
                    }
                }
            }
        } else {
            controllers = [Controller::default(); 3];
        }
        if latched {
            health.set_low();
            // The relative reference may have been lost. Reset at reference pose.
            core::future::pending::<()>().await;
        }
        health.set_level(if command.is_some() {
            Level::High
        } else {
            Level::Low
        });
        let end = start + Duration::from_micros(PWM_US);
        let on = Instant::now();
        let available = end.saturating_duration_since(on).as_micros();
        let mut edges = [(0u64, 0usize); 3];
        for i in 0..3 {
            last_direction[i] = if MOTOR_REVERSED[i] { -duty[i] } else { duty[i] };
            let width = (duty[i].abs() * available as f32) as u64;
            edges[i] = (width, i);
            if width > 0 {
                motors[i][usize::from(duty[i] < 0.0)].set_high();
            }
        }
        edges.sort_unstable();
        for (width, i) in edges {
            if width > 0 {
                Timer::at(on + Duration::from_micros(width)).await;
                motors[i][usize::from(duty[i] < 0.0)].set_low();
            }
        }
        Timer::at(end).await;
    }
}

fn hall_mode(pin: usize, mode: CnfIn) {
    pac::GPIOA.cr(0).modify(|r| {
        r.set_mode(pin, Mode::INPUT);
        r.set_cnf_in(pin, mode);
    });
}

#[embassy_executor::task]
async fn receive_imu(rx: UartRx<'static, Async>) {
    let mut dma_buf = [0; 128];
    let mut rx = rx.into_ring_buffered(&mut dma_buf);
    let mut buf = [0; 64];
    let mut decoder = Decoder::default();
    let timeout = Duration::from_millis(IMU_TIMEOUT_MS);
    let log_interval = Duration::from_millis(100);
    let mut deadline = Some(Instant::now() + timeout);
    let mut online = false;
    let mut next_log = Instant::now();
    let mut next_error_log = Instant::now();

    loop {
        if deadline.is_some_and(|at| Instant::now() >= at) {
            defmt::warn!("IMU link timed out");
            link_fault();
            deadline = None;
            online = false;
            decoder.reset();
        }
        let received = if let Some(at) = deadline {
            match with_deadline(at, rx.read(&mut buf)).await {
                Ok(result) => result,
                Err(_) => continue,
            }
        } else {
            rx.read(&mut buf).await
        };
        let len = match received {
            Ok(len) => len,
            Err(e) => {
                link_fault();
                decoder.reset();
                let now = Instant::now();
                if now >= next_error_log {
                    defmt::warn!("IMU UART receive failed: {:?}", e);
                    next_error_log = now + log_interval;
                }
                // Embassy restarts reception on the next read after a UART error.
                Timer::after_millis(1).await;
                continue;
            }
        };

        for &byte in &buf[..len] {
            match decoder.push(byte) {
                Err(e) => {
                    link_fault();
                    if Instant::now() >= next_error_log {
                        defmt::warn!("IMU frame error {:?}", defmt::Debug2Format(&e));
                        next_error_log = Instant::now() + log_interval;
                    }
                }
                Ok(None) => {}
                Ok(Some(angles)) => {
                    free(|cs| {
                        COMMAND.borrow(cs).set(Some((
                            [angles.roll, angles.pitch, angles.yaw],
                            Instant::now(),
                        )))
                    });
                    let now = Instant::now();
                    deadline = Some(now + timeout);
                    if !online {
                        defmt::info!("IMU link active");
                        online = true;
                        next_log = now;
                    }
                    if now >= next_log {
                        defmt::info!(
                            "IMU roll={=f32} deg pitch={=f32} deg yaw={=f32} deg",
                            angles.roll,
                            angles.pitch,
                            angles.yaw,
                        );
                        next_log = now + log_interval;
                    }
                }
            }
        }
    }
}
