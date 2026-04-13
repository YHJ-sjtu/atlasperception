"""Simple ACL reference counting helper to avoid duplicate init/finalize."""
from typing import Optional

import acl  # type: ignore

ACL_SUCCESS = 0
ACL_REPEAT_INIT = 100002

_ref_count = 0
_device_id: Optional[int] = None


def ensure_acl(device_id: int) -> None:
    global _ref_count, _device_id
    if _ref_count == 0:
        ret = acl.init()
        if ret not in (ACL_SUCCESS, ACL_REPEAT_INIT):
            raise RuntimeError(f"ACL init failed, ret={ret}")
        ret = acl.rt.set_device(device_id)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"acl.rt.set_device failed, ret={ret}")
        _device_id = device_id
    elif _device_id is not None and _device_id != device_id:
        ret = acl.rt.set_device(device_id)
        if ret != ACL_SUCCESS:
            raise RuntimeError(f"acl.rt.set_device failed, ret={ret}")
    _ref_count += 1


def release_acl() -> bool:
    global _ref_count, _device_id
    if _ref_count == 0:
        return False
    _ref_count -= 1
    if _ref_count == 0:
        if _device_id is not None:
            acl.rt.reset_device(_device_id)
        acl.finalize()
        _device_id = None
        return True
    return False
