class CommandRouter:
    """Route complete named groups; stop all adapters after a partial write."""
    def __init__(self, profile, joint_drivers, base_driver):
        if set(joint_drivers) != set(profile.groups):
            raise ValueError('DRIVER_GROUP_LAYOUT')
        self.groups = profile.groups
        self.joints, self.base = joint_drivers, base_driver
        self.reference = {}
        self.stop_failures = ()

    def write_joints(self, target):
        selected = [(g, names) for g, names in self.groups.items() if names and set(names) <= set(target)]
        if not selected or set(target) != {j for _, names in selected for j in names}:
            raise RuntimeError('JOINT_ROUTE_MISMATCH')
        try:
            for group, names in selected:
                self.joints[group].write_positions({j: target[j] for j in names})
        except RuntimeError as exc:
            if len(selected) == 1:
                raise
            # A backend can accept its packet before another rejects. Stop all
            # endpoints and leave the higher-level executor to revoke the lease.
            failures = self.request_stop()
            raise RuntimeError('PARTIAL_WRITE:'+group+':'+str(exc)+
                               (':STOP_FAILED:'+','.join(failures) if failures else '')) from exc
        self.reference.update(target)  # Update only after the adapter accepts.

    def write_base(self, velocity):
        if self.base is None:
            raise RuntimeError('UNSUPPORTED_CAPABILITY')
        self.base.write_velocity(velocity)

    def request_stop(self):
        failures = []
        # One failed endpoint must not prevent stopping the remaining devices.
        devices = dict(self.joints)
        if self.base is not None:
            devices['base'] = self.base
        for name, driver in devices.items():
            try:
                driver.request_stop()
            except RuntimeError:
                failures.append(name)
        self.reference.clear()
        self.stop_failures = tuple(sorted(set(self.stop_failures) | set(failures)))
        return self.stop_failures
