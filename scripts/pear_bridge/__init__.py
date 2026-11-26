#!/usr/bin/env python3
"""PEAR online planner <-> XLeRobot bridge (planning only in Phase A).

Modules
-------
``client``       two-step Gradio SSE call to the PEAR ``/generate_action`` API
``plan_parser``  Chinese free-text steps -> whitelisted structured actions
``plan``         CLI: call PEAR (or read a saved reply) and print the plan

Phase A never sends a command to the robot.  The whitelist covers base motion
(``forward_m``/``turn_deg``), stop/come/look/report, and marks everything else
(especially arm manipulation) as ``unsupported``.
"""
