import hashlib
from integrity import matches_frozen_bytes


def test_original_pointer_and_exact_lfs_payload_are_both_verified():
    payload=b'unchanged model bytes'
    pointer=('version https://git-lfs.github.com/spec/v1\noid sha256:'+hashlib.sha256(payload).hexdigest()+'\nsize '+str(len(payload))+'\n').encode()
    frozen=hashlib.sha256(pointer).hexdigest()
    assert matches_frozen_bytes(pointer,frozen)
    assert matches_frozen_bytes(payload,frozen,pointer)
    assert not matches_frozen_bytes(payload+b'tampered',frozen,pointer)
    assert not matches_frozen_bytes(payload,frozen,pointer.replace(b'size 21',b'size 22'))
    wrong_size=pointer.replace(b'size 21',b'size 22')
    assert not matches_frozen_bytes(payload,hashlib.sha256(wrong_size).hexdigest(),wrong_size)
    forged=pointer.replace(hashlib.sha256(payload).hexdigest().encode(),hashlib.sha256(b'forged').hexdigest().encode())
    assert not matches_frozen_bytes(b'forged',frozen,forged)


def test_regular_frozen_file_cannot_use_lfs_fallback():
    data=b'original algorithm'
    frozen=hashlib.sha256(data).hexdigest()
    assert matches_frozen_bytes(data,frozen)
    assert not matches_frozen_bytes(b'new algorithm',frozen,data)


def test_cached_shell_inventory_is_keyed_by_bytes_and_not_mutable(root):
    from integrity import inspect_shell, historical_shell
    source=historical_shell(root)
    first=inspect_shell(source)
    first['effective']['run_choice']['body']='corrupted caller data'
    assert inspect_shell(source)['effective']['run_choice']['body']!='corrupted caller data'
    assert inspect_shell(source+b'\n# changed bytes\n')['sha256']!=inspect_shell(source)['sha256']
