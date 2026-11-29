"""Compile the retained ROS compositions without historical Shell or programs."""
import hashlib
from .registry import config_directory
from washbot_debug_control.profiles.loader import safe_yaml
from washbot_debug_control.profiles.schema import reference_path
from washbot_debug_control.model import CommandPlan,PlanStep
from washbot_debug_control.environment import EnvironmentPlan


class Planner:
    def __init__(self,registry):
        self.registry=registry
        self.bindings=safe_yaml((config_directory()/'runtime_bindings.yaml').read_text())

    def follow_arguments(self,mode):
        return dict(self.bindings['workbay_arguments'][mode])

    def configuration(self,mode):
        profile=self.registry.resolve(mode)
        sources=[]
        for source in profile.get('config_sources',[]):
            path=reference_path(self.registry.root,source)
            sources.append({'path':str(path),'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
        return {'sources':sources,'legacy_shell_read':False,
                'runtime_parameters':'NOT_OBSERVED','profile':profile['id']}

    def plan(self,requested,environment=None,inputs=None,prompt=None,artifact_manifests=()):
        mode=str(requested)
        if mode in self.registry.modes:
            from washbot_debug_control.workflows import plan_workflow
            return plan_workflow(self.registry,mode,inputs or {})
        profile=self.registry.resolve(mode)
        if mode=='51':
            from washbot_debug_control.photo import plan_photo
            return plan_photo(self.registry,inputs,prompt)
        if mode=='32.8':
            from washbot_debug_control.camera import plan_measurement
            return plan_measurement(self.registry,(inputs or {}).get('arguments',[]))
        from .static_profiles import compile_profile
        contract=compile_profile(self.registry.static_profiles[mode],inputs,prompt=prompt,
            planner=self,environment=environment,artifact_manifests=artifact_manifests)
        return CommandPlan(mode,mode,profile['runner'],'static_profile',profile['motion_capable'],
            tuple(PlanStep('start_launch' if s.get('component')=='workbay_mapping' and 'argv' in s else s['operation'],s.get('component',''),
                {**s,'args':dict(a.split(':=',1) for a in s['argv'][4:])} if s.get('component')=='workbay_mapping' and 'argv' in s else s) for s in contract['stages']),
            tuple(profile.get('readiness',())),EnvironmentPlan.build(self.registry.root,mode,environment).to_dict(),
            runtime_supported=False,static_contract=contract)
