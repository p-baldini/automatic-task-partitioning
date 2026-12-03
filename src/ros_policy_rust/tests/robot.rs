use super::*;

#[test]
fn wide_is_more_than_a_prey() {
    assert!(!is_wide(&[0.0, 0.5, 0.5, 0.5, 0.0])); // a prey: at most 3 central sensors
    assert!(is_wide(&[0.5, 0.5, 0.5, 0.0, 0.0]));
    assert!(is_wide(&[0.5, 0.5, 0.5, 0.5, 0.0]));
}

#[test]
fn zones_from_the_ground() {
    let on = |ground: Vec<f32>| zone(&Robot { ground, ..Robot::default() });
    assert_eq!(on(vec![]), None);
    assert_eq!(on(vec![0.0, 0.0]), Some(Zone::Nest));
    assert_eq!(on(vec![0.2, 0.3]), Some(Zone::Gradient));
    assert_eq!(on(vec![0.6, 0.6]), Some(Zone::Source));
    assert_eq!(on(vec![0.8, 0.3]), Some(Zone::Band)); // straddling the band
}

#[test]
fn direction_inverts_velocity() {
    let (linear, angular) = direction(velocity(0.05, 0.5));
    assert!((linear - 0.05).abs() < 1e-9 && (angular - 0.5).abs() < 1e-9);
}

#[test]
fn senses_encode_the_nest_and_the_neighbors() {
    let robot = Robot { nest: Some((0.0, 1.0)), neighbors: vec![(0.1, 0.0)], ..Robot::default() };
    let senses = senses(&robot);
    assert_eq!(senses.len(), SENSES);
    assert_eq!(senses[9], 1.0); // the nest is known,
    assert!((senses[12] - 1.0).abs() < 1e-9); // on the left
    assert_eq!(senses[13], 1.0); // a robot is ahead
    assert!(senses[..9].iter().all(|&s| s == 0.0)); // nothing seen, no floor reading yet
}
