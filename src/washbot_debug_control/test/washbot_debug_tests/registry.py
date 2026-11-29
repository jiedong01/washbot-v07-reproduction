"""Retained composition contracts used only by algorithm and safety tests."""
from pathlib import Path
from washbot_debug_control.profiles.loader import Registry as ProductRegistry, safe_yaml, workspace_root


def config_directory():
    return Path(__file__).parent/'config'


class Registry(ProductRegistry):
    def __init__(self,data,root):
        super().__init__(data,root)
        self.component_profiles=data['component_profiles']
        self.static_profiles=safe_yaml((config_directory()/'static_profiles.yaml').read_text())['profiles']

    @classmethod
    def load(cls,root=None,path=None):
        path=Path(path) if path else config_directory()/'registry.yaml'
        return cls(safe_yaml(path.read_text()),workspace_root(root))

    def resolve(self,name):
        if str(name) in self.component_profiles:return self.component_profiles[str(name)]
        return super().resolve(name)
