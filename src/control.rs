use crate::config::*;

pub fn wrap(degrees: f32) -> f32 {
    let angle = degrees % 360.0;
    if angle > 180.0 {
        angle - 360.0
    } else if angle < -180.0 {
        angle + 360.0
    } else {
        angle
    }
}

#[derive(Default, Clone, Copy)]
pub struct Controller {
    integral: f32,
    previous: Option<f32>,
    motion: Option<(u64, u16, bool)>,
}

impl Controller {
    pub fn step(
        &mut self,
        axis: usize,
        target: f32,
        position: f32,
        raw: u16,
        dt: f32,
        ms: u64,
    ) -> Result<f32, ()> {
        let error = wrap(wrap(target) - wrap(position));
        let velocity = self
            .previous
            .replace(position)
            .map_or(0.0, |p| (position - p) / dt);
        if error.abs() <= DEADBAND_DEG {
            self.integral = 0.0;
            self.motion = None;
            return Ok(0.0);
        }
        let [kp, ki, kd] = PID[axis];
        let base = kp * error - kd * velocity;
        let delta = ki * error * dt;
        if (base + self.integral).abs() < 1.0 || (base + self.integral) * delta < 0.0 {
            self.integral = (self.integral + delta).clamp(-1.0, 1.0);
        }
        let duty = (base + self.integral).clamp(-1.0, 1.0);
        if duty == 0.0 {
            self.motion = None;
        } else {
            let direction = duty > 0.0;
            let evidence = self.motion.get_or_insert((ms, raw, direction));
            if raw.abs_diff(evidence.1) >= STALL_COUNTS || evidence.2 != direction {
                *evidence = (ms, raw, direction);
            } else if ms - evidence.0 >= STALL_MS {
                return Err(());
            }
        }
        Ok(if MOTOR_REVERSED[axis] { -duty } else { duty })
    }
}
