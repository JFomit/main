// Axis order throughout is roll, pitch, yaw.
#[allow(dead_code)]
pub enum RxPin {
    PA10,
    PB7,
    PA3,
    PB11,
}
pub const UART_RX_PIN: RxPin = RxPin::PA10;
pub const UART_BAUD_RATE: u32 = 115_200;
pub const IMU_TIMEOUT_MS: u64 = 250;

// GPIOA ADC inputs. PA3 is reserved for the optional USART2 route.
pub const HALL_PINS: [usize; 3] = [0, 1, 2];
// GPIOB H-bridge inputs and active-high healthy output.
// Available GPIOB pins: 0, 1, 5, 6, 8, 9, 10, 12 through 15.
pub const MOTOR_PINS: [[usize; 2]; 3] = [[12, 13], [14, 15], [0, 1]];
pub const HEALTH_PIN: usize = 5;
pub const MOTOR_REVERSED: [bool; 3] = [false; 3];

#[derive(Clone, Copy)]
#[allow(dead_code)]
pub enum Mount {
    Parallel,
    Perpendicular,
}
pub const MOUNT: [Mount; 3] = [Mount::Perpendicular; 3];
// Measured ADC extrema over a complete turn. Replace defaults after calibration.
pub const HALL_RANGE: [(u16, u16); 3] = [(800, 3295); 3];
pub const HALL_INVERTED: [bool; 3] = [false; 3];
// Duty per degree, duty per degree-second, duty per degree/second.
pub const PID: [[f32; 3]; 3] = [[0.025, 0.0, 0.0]; 3];
pub const DEADBAND_DEG: f32 = 1.5;
pub const PWM_US: u64 = 10_000;
pub const STALL_MS: u64 = 1000;
pub const STALL_COUNTS: u16 = 20;
pub const PROBE_INTERVAL_MS: u64 = 100;
pub const PROBE_SETTLE_US: u64 = 200;
pub const PROBE_MAX_DELTA: u16 = 500;

const _: () = {
    let outputs = [
        HEALTH_PIN,
        MOTOR_PINS[0][0],
        MOTOR_PINS[0][1],
        MOTOR_PINS[1][0],
        MOTOR_PINS[1][1],
        MOTOR_PINS[2][0],
        MOTOR_PINS[2][1],
    ];
    let mut used = 0u32;
    let mut i = 0;
    while i < outputs.len() {
        let p = outputs[i];
        assert!(matches!(p, 0 | 1 | 5 | 6 | 8 | 9 | 10 | 12..=15) && used & (1 << p) == 0);
        used |= 1 << p;
        i += 1;
    }
    i = 0;
    used = 0;
    while i < 3 {
        let p = HALL_PINS[i];
        assert!(p < 8 && p != 3 && used & (1 << p) == 0);
        assert!(HALL_RANGE[i].0 < HALL_RANGE[i].1 && HALL_RANGE[i].1 <= 4095);
        used |= 1 << p;
        i += 1;
    }
};
