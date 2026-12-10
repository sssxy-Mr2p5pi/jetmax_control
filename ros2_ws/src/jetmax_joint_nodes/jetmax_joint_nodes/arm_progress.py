"""Directional progress from distinct post-write bus reads of one goal."""

def arm_progress(op, value, receipt, tolerance):
    # Called once for each actual bus reply to this session's active write.
    direction = 1 if op.target >= op.origin_raw else -1
    progress = direction * (value - op.origin_raw)
    if abs(value - op.target) <= tolerance:
        return None
    if progress < op.best_progress - tolerance:
        return 'Moved away from the commanded direction'
    if progress >= op.best_progress + 3:
        op.best_progress, op.progress_at = progress, receipt
    if not op.progress_at:
        if receipt - op.sent_at > min(3.6, op.duration_ms / 1000 + 0.4):
            return 'No progress after confirmed write'
    elif receipt - op.progress_at > 1.3:
        return 'Progress stopped outside target window'
    return None

