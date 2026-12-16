//! The sensors a station must serve, each with its own working range: the input of the joint
//! ranking of the station-design study.

use serde::{Deserialize, Serialize};

use super::poses::WorkingRange;
use super::rigs::{DesignRig, RigKind};
use crate::error::CoreError;

/// One sensor of the study: a rig and the working range it is judged in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SensorSpec {
    pub id: String,
    pub kind: RigKind,
    pub working_range: WorkingRange,
}

impl SensorSpec {
    /// `rig` (nominal or imported) under this sensor's id, focused at the range's focus height.
    pub fn apply_to(&self, mut rig: DesignRig) -> DesignRig {
        rig.id.clone_from(&self.id);
        rig.focus_at(self.working_range.focus_m);
        rig
    }
}

/// The sensors of a study (a JSON document).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudySensors {
    pub sensors: Vec<SensorSpec>,
}

impl StudySensors {
    /// The three sensors of the station: the six-camera laser ring at 75…175 mm (focused at
    /// 140 mm), the three-camera rig at 155…200 mm (focused at 175 mm) and the nominal long-range
    /// ring at 175…275 mm (focused at its 250 mm optimum). Heights are from the plane of the
    /// entrance pupils.
    pub fn three_sensors() -> Self {
        let sensor = |kind: RigKind, z: [f64; 2], levels: usize| SensorSpec {
            id: kind.default_id().into(),
            kind,
            working_range: WorkingRange::new(z[0], z[1], kind.default_focus_m(), levels),
        };
        Self {
            sensors: vec![
                sensor(RigKind::SixCamera, [0.075, 0.175], 5),
                sensor(RigKind::ThreeCamera, [0.155, 0.200], 4),
                sensor(RigKind::LongSixCamera, [0.175, 0.275], 5),
            ],
        }
    }

    /// # Errors
    /// No sensor, a duplicate id or an invalid range.
    pub fn validate(&self) -> Result<(), CoreError> {
        if self.sensors.is_empty() {
            return Err(CoreError::InvalidConfig("no sensor".into()));
        }
        for (i, s) in self.sensors.iter().enumerate() {
            s.working_range.validate()?;
            if self.sensors[..i].iter().any(|o| o.id == s.id) {
                return Err(CoreError::InvalidConfig(format!(
                    "duplicate sensor `{}`",
                    s.id
                )));
            }
        }
        Ok(())
    }

    /// The sensor `id`.
    pub fn get(&self, id: &str) -> Option<&SensorSpec> {
        self.sensors.iter().find(|s| s.id == id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::station_design::nominal_rig;

    #[test]
    fn the_three_sensors_have_their_own_ranges_and_round_trip() {
        let sensors = StudySensors::three_sensors();
        sensors.validate().unwrap();
        let rig6 = sensors.get("rig6").unwrap();
        assert_eq!(
            [rig6.working_range.z_min_m, rig6.working_range.z_max_m],
            [0.075, 0.175]
        );
        let long = sensors.get("long6").unwrap();
        assert_eq!(long.working_range.focus_m, 0.250);
        assert!(
            long.working_range
                .heights_m()
                .iter()
                .any(|z| (z - 0.25).abs() < 1e-12)
        );
        let json = serde_json::to_string(&sensors).unwrap();
        assert_eq!(
            serde_json::from_str::<StudySensors>(&json).unwrap(),
            sensors
        );
        let mut dup = sensors.clone();
        dup.sensors.push(dup.sensors[0].clone());
        assert!(dup.validate().is_err());
        let rig = rig6.apply_to(nominal_rig(RigKind::SixCamera));
        assert_eq!(rig.id, "rig6");
    }
}
