"""Small matched-condition comparison; simulation only, no SDK or hardware."""
from simulation.lqr_standing import WrenchLQR
from simulation.push_test import load_model, push


def main():
    print("SIMULATION ONLY | 60 N / 0.1 s | 2 ms step | nominal unloaded robot")
    print("direction delay controller peak[deg] recovery[s] shift[mm] effort[Nm^2 s] preheight[m] min_contacts status")
    for direction in ("left", "forward", "backward"):
        for delay in (0., .01):
            for name, gravity, factory in (("pd+gravity", True, None),
                                            ("lqr", False, WrenchLQR)):
                try:
                    r = push(load_model(), gravity, direction, 60., delay=delay,
                             controller_factory=factory)
                    print(f"{direction:8} {1000*delay:5.0f} {name:11} "
                          f"{r['peak_deg']:9.3f} {r.get('recovery_s',float('inf')):11.3f} "
                          f"{r.get('body_shift_mm',float('nan')):9.2f} {r.get('effort',float('nan')):12.1f} "
                          f"{r.get('prepush_base_z_m',float('nan')):11.5f} "
                          f"{str(r.get('minimum_foot_contacts', 'n/a')):12} "
                          f"{'FAIL' if r['failed'] else 'no fall/rattle'}", flush=True)
                except (RuntimeError, ValueError) as e:
                    print(f"{direction} {1000*delay:g} {name}: CONTROLLER_STOP: {e}", flush=True)


if __name__ == "__main__":
    main()
