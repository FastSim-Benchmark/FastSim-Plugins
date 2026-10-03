import pytest
from fastsim_plugin_replay.render_contract import verify_structural_render_contract
from fastsim_plugin_replay.errors import ReplayCompatibilityError

def manifest(backend,fluid_sha='a'*64):
    return {'backend':{'alias':backend},'rates':{'physics_hz':120,'control_hz':24,'rate_policy':'exact'},
            'components':[{'identity':'scene://test/panel','kind':'environment','variant':backend,'manifest_sha256':backend},
                          {'identity':'fluid://test/water','kind':'fluid','variant':'*','manifest_sha256':fluid_sha}]}

def test_explicit_crossbackend_metadata_precheck():
    verify_structural_render_contract(manifest('genesis'),manifest('isaaclab'))

def test_changed_procedural_definition_rejected():
    with pytest.raises(ReplayCompatibilityError,match='procedural'):
        verify_structural_render_contract(manifest('genesis'),manifest('isaaclab','b'*64))
