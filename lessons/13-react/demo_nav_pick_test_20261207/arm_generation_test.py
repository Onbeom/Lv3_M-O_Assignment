"""Pure interpretation of a NEW actual producer's generation metadata; old receiver statuses unsupported."""
import math


def source_stamp(d,boot_id,expected_wrapper_sha):
    if type(d) is not dict:raise ValueError('status_dictionary_required')
    source=d.get('test_status_source');s=d.get('status_seq');ja=d.get('joint_age_s');ga=d.get('grip_age_s')
    if type(source) is not dict:raise ValueError('original_headerless_ARM_status_freshness_unsupported')
    start=source.get('generated_ros_s')
    if (type(s) is not int or s<0 or source.get('schema')!='demo_actual_producer_generation_v1'
        or source.get('boot_id')!=boot_id or source.get('wrapper_sha256')!=expected_wrapper_sha or source.get('source_seq')!=s
        or any(type(x) not in (int,float) or not math.isfinite(x) or x<0 for x in (start,ja,ga))):
        raise ValueError('unknown_actual_producer_generation')
    return start-max(ja,ga),s
