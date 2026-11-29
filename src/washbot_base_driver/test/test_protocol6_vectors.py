"""Firmware handoff bytes checked independently of the ROS workflow."""
import json
from pathlib import Path
import struct
import sys
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from protocol6_sim import decode,MOTION,p4,MCU
VECTORS=json.loads((ROOT/'test/data/protocol6_vectors.json').read_text())['vectors']


@pytest.mark.parametrize('vector',VECTORS,ids=lambda v:v['name'])
def test_golden_vector_length_crc_endian_and_fields(vector):
    frame=bytes.fromhex(vector['hex'])
    if vector['name']=='bad_crc':
        with pytest.raises(ValueError,match='length_crc'):decode(frame)
        return
    kind,seq,payload=decode(frame)
    assert kind==vector['type'] and seq==vector['seq'] and len(payload)==vector['payload_length']
    if 'decoded' in vector:
        assert tuple(vector['decoded'].values())==struct.unpack(MOTION,payload)
        assert p4.encode_frame(kind,seq,struct.pack(MOTION,*vector['decoded'].values()))==frame
    if vector['name']=='legacy_CMD_VEL_FORBIDDEN':
        m=MCU();m.handle(frame,m.last);assert m.rejected==1 and not m.tracking
