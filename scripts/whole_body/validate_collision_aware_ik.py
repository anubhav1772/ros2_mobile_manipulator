"""Independent sampled clearance audits and V2 collision-aware QP regressions."""
import argparse
import json
from pathlib import Path
import numpy as np
from .collision_constraints import CollisionSettings
from .collision_aware_ik import CollisionAwareIK, advance, gaps, check_sample
from .validate_qp_ik import audit_history


def audit_clearances(oracle, result, z, whole_body, cfg, samples=8):
    """Re-query all protected pairs on a denser grid along accepted commands."""
    initial = oracle.sample(result.q_history[0], result.base_history[0], z)
    previous = gaps(initial)
    minimum = min(previous.values()); initial_gap = minimum
    violations = int(minimum < -cfg.clearance_tolerance_m)
    penetrations = sum(r.distance <= 1e-9 for r in initial)
    checked, recovery_regressions = 1, 0
    def self_violation(values):
        return any(gap < -cfg.clearance_tolerance_m and not any(str(k).startswith('world:') for k in pair) for pair,gap in values.items())
    self_violating_states = int(self_violation(previous))
    def obstacle_violation(values):
        return any(gap < -cfg.clearance_tolerance_m and 'world:planning_obstacle' in pair for pair,gap in values.items())
    obstacle_violating_states = int(obstacle_violation(previous))
    worst_pair = min(previous, key=previous.get)
    for i, (u, dt) in enumerate(zip(result.velocity_history,result.dt_history)):
        for f in np.linspace(1./samples,1.,samples):
            q,b = advance(result.q_history[i],result.base_history[i],u,dt*f,whole_body)
            rows = oracle.sample(q,b,z); now = gaps(rows)
            local = min(now.values())
            if local < minimum:
                minimum, worst_pair = local, min(now,key=now.get)
            violations += int(local < -cfg.clearance_tolerance_m)
            self_violating_states += int(self_violation(now))
            obstacle_violating_states += int(obstacle_violation(now))
            penetrations += sum(r.distance <= 1e-9 for r in rows)
            recovery_regressions += int(not check_sample(rows,previous,cfg.clearance_tolerance_m))
            checked += 1; previous = now
    final = min(previous.values())
    # Recovery is not a safe-from-start trajectory and must not be called one.
    passed = not violations and not penetrations
    recovery_passed = cfg.allow_recovery and initial_gap < -cfg.clearance_tolerance_m and final >= -cfg.clearance_tolerance_m and not penetrations and not recovery_regressions
    return dict(passed=bool(passed), recovery_passed=bool(recovery_passed), initial_min_gap_m=float(initial_gap), minimum_gap_or_lower_bound_m=float(minimum), final_min_gap_m=float(final), worst_pair=list(worst_pair), sampled_states=checked, violating_states=violations, self_violating_states=self_violating_states, obstacle_violating_states=obstacle_violating_states, penetrating_pair_samples=penetrations, recovery_regressions=recovery_regressions)


def evaluate_case(solver,oracle,q,b,z,offset,cfg,name,expect='safe'):
    target = solver.robot.forward(q,b,z); target[:3,3] += offset
    ordinary = solver.solve(q,target,b,True,z)
    aware = CollisionAwareIK(solver,oracle,cfg).solve(q,target,b,True,z)
    rows = {}
    for label,result in [('ordinary',ordinary),('aware',aware)]:
        clearance = audit_clearances(oracle,result,z,True,cfg)
        motion = audit_history(solver,result)
        rows[label] = dict(status=result.status,converged=result.converged,iterations=result.iterations,position_error_m=result.position_error_m,orientation_error_rad=result.orientation_error_rad,clearance=clearance,motion=motion)
    rows['aware'].update(peak_active_pairs=int(np.max(aware.active_count_history,initial=0)),rejected_steps=aware.rejected_steps,detail=aware.detail)
    a,o = rows['aware'],rows['ordinary']
    # A blocked goal is a valid test only if the ordinary baseline actually violates clearance.
    challenged = o['clearance']['obstacle_violating_states' if name == 'static_wall' else 'self_violating_states' if name.startswith('self_challenge_') else 'violating_states'] > 0
    safe = a['clearance']['passed'] and a['motion']['passed']
    if expect == 'safe':
        passed = safe and a['converged']
    elif expect == 'challenge':
        passed = safe and challenged and a['peak_active_pairs'] > 0 and a['iterations'] > 0
    else:
        passed = safe and (a['converged'] or (a['iterations'] > 0 and a['peak_active_pairs'] > 0))
    print(f"{name}: ordinary={o['status']} gap={o['clearance']['minimum_gap_or_lower_bound_m']:.5g}; aware={a['status']} gap={a['clearance']['minimum_gap_or_lower_bound_m']:.5g}; active={a['peak_active_pairs']}; {'PASS' if passed else 'REVIEW'}",flush=True)
    return dict(case=name,offset_m=list(offset),expect=expect,baseline_challenged=challenged,passed=bool(passed),**rows)


def main():
    from .demo_collision_aware_ik import common_arguments, scene_paths, prepare
    p = argparse.ArgumentParser(description=__doc__)
    common_arguments(p)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--skip-wall',action='store_true',help='Only run robot self-clearance checks (not a full obstacle benchmark)')
    p.add_argument('--self-search',type=int,default=0,help='Try up to N deterministic Cartesian offsets to find an ordinary-QP self-clearance violation; require one if enabled')
    args = p.parse_args()
    if args.self_search < 0:
        p.error('--self-search must be nonnegative')
    cfg = CollisionSettings.load(args.config)
    report = dict(settings=vars(cfg),backend=args.backend,models={},planning_safety_validated=False)
    for variant in ('physics','visual'):
        with scene_paths(args.physics,args.visual) as (physics,visual):
            s,o,q,b,z = prepare(args.urdf,physics,visual,args.policy,cfg,variant,args.backend,args.preset,args.max_iterations)
            cases = [evaluate_case(s,o,q,b,z,[.08,0.,0.],cfg,'horizontal','safe'),evaluate_case(s,o,q,b,z,[.3,.1,-.15],cfg,'combined','safe_or_blocked')]
            challenged = any(r['ordinary']['clearance']['self_violating_states'] > 0 for r in cases)
            if args.self_search and not challenged:
                rng = np.random.default_rng(42)
                for i in range(args.self_search):
                    offset = rng.uniform([-.45,-.45,-.65],[.45,.45,-.1])
                    T = s.robot.forward(q,b,z); T[:3,3] += offset
                    ref = s.solve(q,T,b,True,z)
                    if audit_clearances(o,ref,z,True,cfg)['self_violating_states'] > 0:
                        cases.append(evaluate_case(s,o,q,b,z,offset,cfg,f'self_challenge_{i}','challenge'))
                        challenged = True
                        break
                if not challenged:
                    print(f'{variant}: no ordinary-QP self-clearance violation found; challenge coverage inconclusive',flush=True)
            # A conservative wall starts beyond every bounded robot geom. Floor excluded.
            data = o.set_pose(q,b,z)
            ids = [i for i in o.backend.geometry_ids.values() if o.model.geom_bodyid[i] != 0]
            edge = max(float(data.geom_xpos[i,0]+o.model.geom_rbound[i]) for i in ids)
            wall_x = edge + .18
            wall = [wall_x, float(b[1]), 1.25, .05, 2., 1.25]
            tcp_x = float(s.robot.forward(q,b,z)[0,3])
        if not args.skip_wall:
            box = wall if args.box is None else args.box
            # Target lies beyond the wall's far face; the baseline should cross it.
            with scene_paths(args.physics,args.visual,box) as (physics,visual):
                s,o,q,b,z = prepare(args.urdf,physics,visual,args.policy,cfg,variant,args.backend,args.preset,args.max_iterations)
                dx = box[0]+box[3]+.2-tcp_x
                cases.append(evaluate_case(s,o,q,b,z,[dx,0.,0.],cfg,'static_wall','challenge'))
                cases[-1]['box_center_half_sizes_m'] = list(box)
        report['models'][variant] = dict(cases=cases,self_challenge_exercised=bool(challenged),passed=all(r['passed'] for r in cases) and (not args.self_search or challenged))
    report['passed'] = all(m['passed'] for m in report['models'].values())
    report['wall_test_run'] = not args.skip_wall
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(f"Collision-aware sampled regression: {'PASS' if report['passed'] else 'REVIEW'}; wall test run={not args.skip_wall}")
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
