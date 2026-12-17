"""Multi-robot indoor target search & tracking simulation.

Infrastructure: environment, robot, target, planning, faults, comms, harness,
visualize.  Coordination: strategies (independent, centralized, decentralized
hybrid consensus, KCF baseline), estimator, consensus.  Dispatch: pipeline,
belief-only robot selection and its experiments.  See README.
"""
from .environment import Environment
from .robot import Robot
from .target import Target
from .planning import plan_path
from .harness import SimConfig, Simulation, run_trials

__all__ = ["Environment", "Robot", "Target", "plan_path", "SimConfig", "Simulation", "run_trials"]
