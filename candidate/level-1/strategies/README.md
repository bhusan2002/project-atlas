# Candidate Strategies

Use this directory to organize reusable planning, obstacle-routing, waypoint-generation, or trajectory-optimization helpers imported by `candidate/controller/missionController.js`.

Keep helper modules pure ES modules (no Node-only filesystem imports) so they run identically in the headless CLI, browser dashboard, and private evaluator.
