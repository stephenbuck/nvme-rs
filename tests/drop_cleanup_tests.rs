//! A controller that is dropped without `detach` leaves the subsystem the same way: its presence bit and its reservation registrations go.
use ssd_dma_fw_embassy::Ssd;

#[test]
fn dropping_a_controller_removes_it_from_the_subsystem() {
    let a = Ssd::new();
    let b = a.add_controller().expect("second controller");
    assert_eq!(a.sub.controller_count(), 2);
    drop(b);
    assert_eq!(a.sub.controller_count(), 1, "the dropped controller is gone");
    let c = a.add_controller().expect("the slot can be used again");
    assert_eq!(a.sub.controller_count(), 2);
    c.detach();
    assert_eq!(a.sub.controller_count(), 1);
}

#[test]
fn a_power_cycle_still_works_and_does_not_double_remove() {
    let a = Ssd::new();
    let a = a.power_cycle();
    assert_eq!(a.sub.controller_count(), 1);
    let b = a.add_controller().expect("second");
    drop(b);
    assert_eq!(a.sub.controller_count(), 1);
}
