//! A change of the frame the world is measured in: another planet stands
//! still from now on, and what stood still moves.
//!
//! Nothing goes anywhere in it. So the simulation is not told of new places,
//! which would be jumps: all it has is seen from the new frame at once, by one
//! rigid transform for the ground and what is on it. They stay together
//! exactly, no ground has to load, and no run waits.

use glam::{DQuat, DVec3};
use pulsar_scenedb::Entity;
use pulsar_solids::Placement;
use rapier3d::prelude::*;

use crate::components::{body_reframed, character_reframed};
use crate::ground::is_ground;
use crate::math::{metres, single};
use crate::sim::Sim;
use crate::space::Group;

/// The frame the world is measured in changed. A point at `p` is at
/// `rotation * p + translation` from now on, and what moved at `v` there moves
/// at `rotation * (v - velocity - spin x (p - about))`.
#[derive(Clone, Copy, Debug)]
pub struct Reframe {
    pub rotation: DQuat,
    pub translation: DVec3,
    /// How fast the new frame moves in the old one, m/s at `about`.
    pub velocity: DVec3,
    /// How it turns there, rad/s.
    pub spin: DVec3,
    pub about: DVec3,
    /// The object that stands still from now on.
    pub still: Entity,
}

impl Reframe {
    /// What is at `at` in the old frame, in the new one.
    pub fn place(&self, at: &Placement) -> Placement {
        self.before(0.0).then(at)
    }

    /// `v` of something at `p`, both of the old frame, in the new one.
    pub fn velocity_of(&self, p: DVec3, v: DVec3) -> DVec3 {
        self.rotation * (v - self.velocity - self.spin.cross(p - self.about))
    }

    pub(crate) fn spin_of(&self, spin: DVec3) -> DVec3 {
        self.rotation * (spin - self.spin)
    }

    /// From the old frame to the new one `seconds` before now: the new one was
    /// not where it is, and the simulation is a little behind the scene.
    pub(crate) fn before(&self, seconds: f64) -> Placement {
        let turn = self.rotation * DQuat::from_scaled_axis(self.spin * seconds);
        let about = self.rotation * self.about + self.translation;
        Placement {
            position: about - turn * (self.about - self.velocity * seconds),
            rotation: turn,
        }
    }

    /// The object at `at` in the new frame was there in the old one.
    pub(crate) fn back(&self, at: DVec3) -> DVec3 {
        self.rotation.inverse() * (at - self.translation)
    }
}

impl Sim {
    /// Everything is seen from another frame. The sources of ground are shown
    /// where the scene has them in it already.
    pub(crate) fn reframe(&mut self, change: &Reframe) {
        let behind = f64::from(self.behind_by());
        let to = change.before(behind);
        let then = Reframe {
            rotation: to.rotation,
            translation: to.position,
            about: change.about - change.velocity * behind,
            ..*change
        };
        let mut ground = std::mem::take(&mut self.ground);
        ground.reframed(self, &change.before(0.0), &to, change.still);
        let bodies: Vec<_> = self
            .bodies
            .iter()
            .filter(|(_, body)| !is_ground(body.user_data))
            .map(|(handle, _)| handle)
            .collect();
        for handle in bodies {
            self.see_body(handle, &then, &to);
        }
        self.ground = ground;
        body_reframed(self);
        character_reframed(self, &then);
    }

    fn see_body(&mut self, handle: RigidBodyHandle, change: &Reframe, to: &Placement) {
        let Some(body) = self.bodies.get(handle) else {
            return;
        };
        let group = Group::of(body.user_data);
        let at: Placement = self.at(body).into();
        let next: Placement = self.space.at(group, body.next_position()).into();
        let middle = self.space.world(group, body.center_of_mass());
        let velocity = change.velocity_of(middle, metres(body.linvel()));
        let spin = change.spin_of(metres(body.angvel()));
        self.put(handle, &to.then(&at).into());
        if let Some(walks) = self.walking.get_mut(&handle) {
            *walks = single(change.velocity_of(at.position, metres(*walks)));
        }
        let Some(body) = self.bodies.get_mut(handle) else {
            return;
        };
        if body.is_dynamic() {
            body.set_linvel(single(velocity), true);
            body.set_angvel(single(spin), true);
        } else if body.is_kinematic() {
            let group = Group::of(body.user_data);
            let next = self.space.pose(group, &to.then(&next).into());
            body.set_next_kinematic_position(next);
        }
    }
}
