const EXTREMUM_REGION: f32 = 0.90;
// Confirm a crossing after the signal retreats by 0.5% of its calibrated ADC span.
const EXTREMUM_HYSTERESIS: f32 = 0.01;

enum SignalExtremum {
    Seeking,
    Observing(f32),
    Crossed,
}

pub struct RotationTracker {
    extremum: SignalExtremum,
    reflected: bool,
    previous_sine: f32,
    previous_phase: f32,
    rotation: f32,
}

impl RotationTracker {
    pub fn new(sine: f32) -> Self {
        Self {
            extremum: if sine.abs() >= EXTREMUM_REGION {
                SignalExtremum::Observing(sine)
            } else {
                SignalExtremum::Seeking
            },
            reflected: false,
            previous_sine: sine,
            previous_phase: libm::asinf(sine).to_degrees(),
            rotation: 0.0,
        }
    }

    pub fn update(&mut self, sine: f32, commanded_direction: f32) -> f32 {
        let mut phase_sine = sine;
        match self.extremum {
            SignalExtremum::Seeking => {
                let approaching = (sine - self.previous_sine) * sine > 0.0;
                if sine.abs() >= EXTREMUM_REGION && approaching {
                    self.extremum = SignalExtremum::Observing(sine);
                }
            }
            SignalExtremum::Observing(peak) => {
                let retreat = (peak - sine) * peak.signum();
                if retreat >= EXTREMUM_HYSTERESIS {
                    // At a peak the signal alone cannot distinguish a reversal
                    // from a crossing. Use the last applied logical direction.
                    self.reflected = if commanded_direction == 0.0 {
                        !self.reflected
                    } else {
                        (sine - peak) * commanded_direction < 0.0
                    };
                    self.extremum = SignalExtremum::Crossed;
                } else if retreat > 0.0 {
                    phase_sine = peak;
                } else {
                    self.extremum = SignalExtremum::Observing(sine);
                }
            }
            SignalExtremum::Crossed => {}
        }
        if matches!(self.extremum, SignalExtremum::Crossed) && sine.abs() < EXTREMUM_REGION {
            self.extremum = SignalExtremum::Seeking;
        }

        let principal = libm::asinf(phase_sine).to_degrees();
        let phase = if self.reflected {
            180.0 - principal
        } else {
            principal
        };
        let mut delta = phase - self.previous_phase;
        if delta > 180.0 {
            delta -= 360.0;
        } else if delta < -180.0 {
            delta += 360.0;
        }

        self.previous_sine = sine;
        self.previous_phase = phase;
        self.rotation += delta;
        self.rotation
    }
}
