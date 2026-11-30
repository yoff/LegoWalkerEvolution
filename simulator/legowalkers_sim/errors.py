"""Shared adapter failures without simulation or orchestration dependencies."""


class AdapterError(ValueError):
    def __init__(self, message, *, construction_connectivity=None, repair_hints=None, joint_preservation=None):
        self.construction_connectivity = construction_connectivity
        self.joint_preservation = joint_preservation
        self.repair_hints = repair_hints
        super().__init__(message)
