"""Checkpoint runtime manager fields selected by curriculum terms."""

from copy import deepcopy

from isaaclab.managers import CurriculumTermCfg
from isaaclab.utils import configclass


@configclass
class ResumableCurriculumTermCfg(CurriculumTermCfg):
    """Curriculum term that restores selected manager fields when training resumes."""

    resume: bool = True
    """Save and restore the fields declared by the curriculum function."""


def resume_fields(*paths: str):
    """Declare runtime field paths on a curriculum function. Placeholders refer to term parameters."""

    def decorate(func):
        func.resume_fields = paths
        return func

    return decorate


def _fields(cfg):
    return cfg if isinstance(cfg, dict) else vars(cfg)


def resume_field_paths(env) -> tuple[str, ...]:
    manager = getattr(env, "curriculum_manager", None)
    if manager is None or not manager.active_terms:
        return ()
    terms = _fields(manager.cfg)
    paths = []
    for name in manager.active_terms:
        term = terms[name]
        if isinstance(term, ResumableCurriculumTermCfg) and term.resume:
            paths.extend(path.format_map(term.params) for path in getattr(term.func, "resume_fields", ()))
    return tuple(paths)


def _runtime_fields(env, paths):
    # Managers own copies of the task config. Resolve from them at save time like modify_term_cfg.
    for path in paths:
        group, *parents, key = path.split(".")
        cfg = getattr(env, f"{group.removesuffix('s')}_manager").cfg
        for part in parents:
            cfg = _fields(cfg)[part]
        yield path, _fields(cfg), key


def curriculum_state(env, paths) -> dict:
    state = {path: deepcopy(fields[key]) for path, fields, key in _runtime_fields(env, paths)}
    state["common_step_counter"] = env.common_step_counter
    return state


def restore_curriculum(env, paths, state: dict, mdp_backend: str) -> None:
    env.common_step_counter = state["common_step_counter"]
    if mdp_backend == "warp":
        from isaaclab_experimental import mdp2

        env.state.arrays[mdp2.steps].torch.fill_(env.common_step_counter)
    for path, fields, key in _runtime_fields(env, paths):
        if path in state:
            fields[key] = deepcopy(state[path])
    for name in env.event_manager.active_terms.get("interval", ()):
        on_resume = getattr(env.event_manager.get_term_cfg(name).func, "on_resume", None)
        if on_resume is not None:
            on_resume()
    # The Z-RL wrapper sampled commands and filled observation history before loading the checkpoint.
    env.reset()
