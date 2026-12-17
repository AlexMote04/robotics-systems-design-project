"""Backend-independent sequence for a fixed-position pick and place."""


def run_pick(execute, *, verify_lift):
    """Lift the object and leave the gripper closed."""
    execute('above', 'above', True)
    execute('descend', 'grasp', True)
    execute('close', 'grasp', False)
    execute('lift', 'lift', False)
    verify_lift()


def run_place(execute, *, verify_above_bin):
    """Move over the destination, verify, then release and retract."""
    execute('transfer over bin', 'transfer', False)
    execute('lower over bin', 'release', False)
    verify_above_bin()
    execute('release', 'release', True)
    execute('retract above bin', 'transfer', True)
    execute('return home', 'home', True)


def run_pick_place(execute, *, verify_lift, verify_above_bin):
    """Run both halves for the original single-command simulation check."""
    run_pick(execute, verify_lift=verify_lift)
    run_place(execute, verify_above_bin=verify_above_bin)
