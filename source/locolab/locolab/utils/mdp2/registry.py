"""Register manager-to-Warp mappings without importing the converter."""

from isaaclab_experimental import mdp2

_TERMS = {}
# Parameter binders read the resolved manager config. Full binders also build the MDP2 use.
_PARAM_BINDERS = {}
_TERM_BINDERS = {}
_VELOCITY_COMMANDS = set()


def warp_for(manager_func, *, bind=None, bind_cfg=None):
    """Pair a manager implementation with its Warp function before constructing the env.

    Rewards and terminations take a world index. Vector observations take world and column
    indices. Optional bind(env, params) supplies additional per-scene parameters.
    Class terms can use bind_cfg(env, cfg) to access the resolved manager instance.
    Remaining arguments bind to config parameters, selected IDs or MDP2 scene fields.
    """

    def register(warp_func):
        _TERMS[manager_func] = mdp2.Term(warp=warp_func)
        _PARAM_BINDERS[manager_func] = (lambda env, cfg: bind(env, cfg.params)) if bind else bind_cfg
        return warp_func

    return register
