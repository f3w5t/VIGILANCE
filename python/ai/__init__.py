"""Python AI pipeline: perception, tracking, prediction, planning and control.

Every input to this package is a virtual-sensor measurement. It never imports simulator scenario code,
never receives actor IDs, actor positions/velocities or ground truth. Ground truth exists only in the
Node/TypeScript evaluation layer, isolated from this process.
"""
