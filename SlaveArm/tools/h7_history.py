"""Bounded observation history for the standalone operator plugins."""
def append_sample(samples, feedback):
    """Mark the gap on the first surviving sample. Preserve distinct fault evidence."""
    if len(samples) >= 1024:
        for i, old in enumerate(samples):
            following = samples[i+1] if i+1 < len(samples) else feedback
            repeated = (old.get('request_id') == following.get('request_id')
                        and old.get('bridge_rejection') == following.get('bridge_rejection'))
            if not old.get('faults') and (not old.get('bridge_rejection') or repeated):
                del samples[i]
                if i < len(samples):
                    samples[i] = dict(samples[i], history_gap=True)
                else:
                    feedback = dict(feedback, history_gap=True)
                break
        else:
            # Refusing further delivery is justified only when fault evidence fills the queue.
            if feedback.get('faults') or feedback.get('bridge_rejection'):
                raise ValueError('未交付故障回执已满')
            return
    samples.append(feedback)
