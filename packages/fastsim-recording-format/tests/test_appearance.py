import hashlib
import json
import pytest
from fastsim_recording_format.appearance import embed_appearance, restore_appearance

PNG = b'\x89PNG\r\n\x1a\nfixture'

def test_texture_is_portable_and_exact_after_source_removed(tmp_path):
    source = tmp_path/'source.png'
    source.write_bytes(PNG)
    snapshot = {'schema':'unirobosim.appearance/1','materials':[{'textures':[{'uri':str(source),'sha256':hashlib.sha256(PNG).hexdigest()}]}]}
    index, assets = embed_appearance(snapshot)
    assert str(source).encode() not in index
    assert snapshot['materials'][0]['textures'][0]['uri'] == str(source)
    source.unlink()
    restored = restore_appearance(index, assets, tmp_path/'target')
    from pathlib import Path
    assert Path(restored['materials'][0]['textures'][0]['uri']).read_bytes() == PNG
    key = next(iter(assets))
    with pytest.raises(ValueError, match='digest'):
        restore_appearance(index, {key:PNG+b'changed'}, tmp_path/'bad')

def test_digest_mismatch_rejected(tmp_path):
    source = tmp_path/'source.png';source.write_bytes(PNG)
    snapshot = {'schema':'unirobosim.appearance/1','materials':[{'textures':[{'uri':str(source),'sha256':'0'*64}]}]}
    with pytest.raises(ValueError, match='digest'):
        embed_appearance(snapshot)

def test_external_recorded_texture_rejected(tmp_path):
    index=json.dumps({'schema':'unirobosim.appearance/1','materials':[{'textures':[{'uri':'/old/machine/path.png'}]}]}).encode()
    with pytest.raises(ValueError, match='embedded'):
        restore_appearance(index, {}, tmp_path)
