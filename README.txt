MONORAIL 

Contents
- monorail_network.py: the user's latest FIX Python source (lift priority guard uses booking is None).
- colab_urgent_FIXED_booking_regression.ipynb: updated Colab notebook; embedded lift-priority test matches dbg/lift_priority_policy_test.py.
- dbg/lift_priority_policy_test.py: updated focused priority/regression tests.
- run_all.sh: quick/full orchestrator; runs compilation, bypass policy test, real-booking non-preemption test, and curve mutation test before simulation.
- dbg/bypass_policy_test.py, dbg/mutation.py, dbg/rebuild_bypass_summary.py, fleet_analysis.py: supporting files for run_all.sh.

Key test change
The old synthetic non-preemption block that only assigned occupied_resources['resource:lift'] = owner_id was removed.
The replacement creates a real booking through NetworkDES.try_move_vehicle(), checks that lift_booking_by_vehicle contains the owner, and checks the source landing, destination landing, destination exit resource and exit node reservations. It retains owner.waiting_for_lift=True, adds a later urgent waiter, and verifies the booked owner progresses toward its reserved landing without losing the cabin or booking.

Run focused tests from the package root:
    python -m py_compile monorail_network.py fleet_analysis.py dbg/*.py
    python -I dbg/bypass_policy_test.py
    python -I dbg/lift_priority_policy_test.py

Run quick end-to-end:
    MODE=quick bash run_all.sh

Run full end-to-end:
    MODE=full bash run_all.sh

No Full DES study was run for this update.
