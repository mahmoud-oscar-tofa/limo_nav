import pytest
from fastapi.testclient import TestClient

from limo_server.api import create_app
from limo_server.backends.mock import MockBackend
from limo_server.funcs import LimoFuncs
from limo_server.registry import Registry
from limo_server.targets import target_class


@pytest.mark.parametrize('text, cls', [
    ('chair', 'chair'), (' Bottle ', 'bottle'), ('find the black box', 'suitcase'),
    ('Find the chairs!', 'chair'), ('go to the dining table', 'dining table'), ('my phone', 'cell phone'),
    ('where is the water bottle', 'bottle'), ('look for a red mug', 'cup'), ('suitcase', 'suitcase'),
])
def test_typed_words_become_a_class(text, cls):
    assert target_class(text) == cls


def test_unknown_words_are_refused_with_suggestions():
    with pytest.raises(ValueError, match='not something the detector knows; try: chair'):
        target_class('find the chiar')
    with pytest.raises(ValueError, match='say what to look for'):
        target_class('find the')


def test_find_sends_the_class_and_maps_lists_saved_maps(tmp_path, monkeypatch):
    (tmp_path / 'maps').mkdir()
    (tmp_path / 'maps' / 'hall.posegraph').write_text('x')
    (tmp_path / 'maps' / 'hall.objects.yaml').write_text('frame_id: map\nobjects:\n- id: a\n- id: b\n')
    (tmp_path / 'maps' / 'old.pgm').write_text('x')
    monkeypatch.setenv('LIMO_DATA', str(tmp_path))
    funcs = LimoFuncs(MockBackend())
    with TestClient(create_app(Registry(funcs), on_shutdown=funcs.close)) as c:
        r = c.post('/call/find', json={'target': 'find the black box'})
        assert r.json()['result'] == {'sent': 'suitcase'}
        assert funcs._backend.sent[-1] == ('find', 'suitcase')
        r = c.post('/call/find', json={'target': 'unicorn'})
        assert r.status_code == 422 and 'not something the detector knows' in r.text
        assert c.post('/call/target', json={'text': 'a sofa'}).json()['result'] == {'class': 'couch'}
        maps = c.post('/call/maps', json={}).json()['result']['maps']
        assert [(m['name'], m['objects']) for m in maps] == [('hall', 2)]
