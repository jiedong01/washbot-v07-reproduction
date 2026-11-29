"""The installed product has six workflows, no historical Shell fallback."""
import builtins,json,shutil,subprocess
from pathlib import Path
import pytest
from washbot_debug_control.cli import main
from washbot_debug_control.profiles.loader import Registry
from washbot_debug_tests.planner import Planner
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.ui import menu,MENU


@pytest.fixture
def without_shell(root,tmp_path,monkeypatch):
    monkeypatch.setenv('HOME',str(tmp_path/'home'))
    dst=tmp_path/'workspace';(dst/'src').mkdir(parents=True)
    shutil.copytree(root/'src/washbot_debug_control',dst/'src/washbot_debug_control',ignore=shutil.ignore_patterns('__pycache__','.pytest_cache'))
    assert not (dst/'debug.sh').exists()
    original=Path.open
    def guarded(path,*args,**kwargs):
        assert path.name!='debug.sh','Runtime attempted a legacy Shell read'
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'open',guarded)
    run=subprocess.run
    def guard_run(argv,*args,**kwargs):
        assert not any(str(v).endswith('debug.sh') for v in argv)
        return run(argv,*args,**kwargs)
    monkeypatch.setattr(subprocess,'run',guard_run)
    return dst


@pytest.mark.parametrize('feature',['auto','manual','camera','rtab','logs','dual_bay'])
def test_each_workflow_plans_without_shell(without_shell,feature,capsys):
    assert main(['--workspace',str(without_shell),'run',feature,'--dry-run'])==0
    data=json.loads(capsys.readouterr().out)
    assert data['mode']==feature and data['runtime_program'] is None
    assert data['static_contract']['legacy_shell_required'] is False


def test_menu_and_log_execution_without_diagnostics(without_shell,tmp_path,monkeypatch,capsys):
    registry=Registry.load(without_shell)
    monkeypatch.setattr(subprocess,'Popen',lambda *a,**k:pytest.fail('menu/logs started a process'))
    assert menu(registry,SessionStore(tmp_path),interactive=False)==0
    assert capsys.readouterr().out.strip()==MENU
    assert main(['--workspace',str(without_shell),'run','logs'])==0
    assert json.loads(capsys.readouterr().out)==[]


def test_retired_entry_has_no_implicit_fallback(root):
    for old in ('48.1','46','51','49','90'):
        with pytest.raises(SystemExit) as e:main(['--workspace',str(root),'run',old])
        assert e.value.code==2
