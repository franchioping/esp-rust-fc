use std::collections::VecDeque;

use nalgebra as na;

use crate::controller::DroneState;

#[derive(Clone, Copy, Default)]
pub struct SensorState {
    pub linear_acceleration_unfiltered: na::Vector3<f32>,
    pub angular_vel_unfiltered: na::Vector3<f32>,
    pub time: f32,
}

pub trait SensFusion {
    fn fuse(&mut self, sens_state: &SensorState) -> DroneState;
}

pub struct AngvelNoFiltering {}

impl SensFusion for AngvelNoFiltering {
    fn fuse(&mut self, sens_state: &SensorState) -> DroneState {
        return DroneState {
            angular_vel: sens_state.angular_vel_unfiltered,
            time: sens_state.time,
        };
    }
}

pub struct LowPassFilter<T> {
    inp_queue: VecDeque<T>,
    a: Vec<f32>,
}

impl<T> LowPassFilter<T>
where
    T: std::ops::Add<Output = T> + std::ops::Mul<f32, Output = T> + Copy + Default,
{
    pub fn new(mut a: Vec<f32>) -> Self {
        let sum: f32 = a.iter().sum();
        for i in 0..a.len() {
            a[i] /= sum;
        }

        Self {
            inp_queue: VecDeque::with_capacity(a.len()),
            a,
        }
    }

    pub fn process(&mut self, mut value: T) -> T {
        self.inp_queue.push_back(value);

        if self.inp_queue.len() > self.a.len() {
            self.inp_queue.pop_front();
        }

        let size = self.a.len().min(self.inp_queue.len());
        for i in 0..size {
            value = value + self.inp_queue[i] * self.a[i];
        }

        value
    }
}
