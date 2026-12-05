"""Validate a planning policy against the audited geometry and saved V2 distances."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
from math import isfinite
from .collision_policy import CollisionPolicy, REVIEW, key, index_pairs, assess_distance

GROUPS = ('home', 'gripper', 'random')


def read_json(path):
    return json.loads(Path(path).read_text())


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def validate_report(inventory, report, paths):
    """Ensure saved reports describe these models and identical audited pair metadata."""
    if not inventory['inventory_passed'] or not report['query_validation_passed'] or not report['comparison']['consistent']:
        raise ValueError('Inventory or distance validation failed')
    if Path(report['urdf']).resolve() != Path(paths['urdf']).resolve():
        raise ValueError('Distance report URDF path mismatch')
    cutoff = float(report['cutoff_m'])
    if not isfinite(cutoff) or cutoff <= 0:
        raise ValueError('Invalid distance cutoff')
    records = {}
    for mode in ('physics', 'visual'):
        if Path(report[mode]['model']).resolve() != Path(paths[mode]).resolve():
            raise ValueError(f'{mode}: distance report model path mismatch')
        audit_pairs = index_pairs(inventory[mode]['pairs'])
        pairs = index_pairs(report[mode]['pairs'])
        if pairs.keys() != audit_pairs.keys():
            raise ValueError(f'{mode}: distance report pair coverage mismatch')
        for k, pair in pairs.items():
            if any(pair.get(field) != v for field, v in audit_pairs[k].items()):
                raise ValueError(f'{mode}: audit metadata mismatch for {k}')
            for group in GROUPS:
                entry = pair[group]
                d, capped = float(entry['minimum_or_lower_bound_m']), entry['minimum_capped']
                if not isfinite(d) or d > cutoff + 1e-10 or not isinstance(capped, bool) or (capped and abs(d-cutoff) > 1e-10):
                    raise ValueError(f'{mode}: invalid saved distance {k} {group}')
        records[mode] = pairs
    if records['physics'].keys() != records['visual'].keys():
        raise ValueError('Physics/visual coverage differs')
    tol = float(report['comparison_tolerance_m'])
    if not isfinite(tol) or tol <= 0:
        raise ValueError('Invalid comparison tolerance')
    for k, pair in records['physics'].items():
        for group in GROUPS:
            x, y = pair[group], records['visual'][k][group]
            if abs(x['minimum_or_lower_bound_m'] - y['minimum_or_lower_bound_m']) > tol:
                raise ValueError(f'Physics/visual minima differ: {k} {group}')
    return records


def characterize(policy, records):
    """Pairwise minima are sufficient for all-sample per-pair checks, not pose counts."""
    results = []
    for k, decision in sorted(policy.decisions.items()):
        row = decision.to_dict()
        row['native_filter_reasons'] = policy.pairs[k]['native_filter_reasons']
        row['groups'] = {}
        for group in GROUPS:
            modes = [records[m][k][group] for m in ('physics', 'visual')]
            # Prefer an exact value if tied. Otherwise the smallest bound is conservative.
            record = min(modes, key=lambda x: (x['minimum_or_lower_bound_m'], x['minimum_capped']))
            d, capped = record['minimum_or_lower_bound_m'], record['minimum_capped']
            row['groups'][group] = dict(minimum_or_lower_bound_m=d, minimum_capped=capped, status=assess_distance(decision, d, capped), penetration_poses_max=max(x['penetration_poses'] for x in modes), slack_or_lower_bound_m=None if decision.margin_m is None else d-decision.margin_m)
        if decision.source_policy in REVIEW:
            if decision.category == 'unresolved':
                if decision.proposal:
                    recommendation = 'REVIEW_PROPOSED_' + decision.proposal.upper()
                elif any(row['groups'][g]['penetration_poses_max'] for g in GROUPS):
                    recommendation = 'INVESTIGATE_PENETRATION_NO_AUTOMATIC_EXEMPTION'
                else:
                    recommendation = 'REVIEW_AS_CLEARANCE'
            else:
                recommendation = 'CHECK_CLEARANCE' if decision.category == 'clearance' else 'APPROVED_PLANNING_EXEMPTION'
            row['review_recommendation'] = recommendation
        results.append(row)
    return results


def summarize(rows):
    summary = {group: dict(Counter(row['groups'][group]['status'] for row in rows)) for group in GROUPS}
    categories = dict(Counter(row['category'] for row in rows))
    unresolved = categories.get('unresolved', 0)
    # Random pose failures are expected; do not require full configuration space to be safe.
    checks = {g: not any(row['groups'][g]['status'] in ('violated', 'unknown') for row in rows) for g in ('home', 'gripper')}
    return dict(categories=categories, pair_status_counts=summary, unresolved_count=unresolved,
                active_clearance_home_passed=checks['home'], active_clearance_gripper_passed=checks['gripper'],
                policy_ready_for_sampled_home_and_gripper=not unresolved and all(checks.values()),
                planning_safety_validated=False)


def write_review_csv(path, rows):
    fields = ['geom_a', 'geom_b', 'source_policy', 'category', 'margin_m', 'proposal', 'proposal_reason', 'review_recommendation', 'native_filter_eligible', 'native_filter_reasons']
    fields += [f'{g}_{field}' for g in GROUPS for field in ('minimum_m', 'capped', 'penetration_poses', 'status')]
    with path.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            if row['source_policy'] not in REVIEW:
                continue
            item = {k: row.get(k) for k in fields if k in row}
            item.update(geom_a=row['pair'][0], geom_b=row['pair'][1], native_filter_reasons=';'.join(row['native_filter_reasons']))
            for g in GROUPS:
                r = row['groups'][g]
                item.update({f'{g}_minimum_m': r['minimum_or_lower_bound_m'], f'{g}_capped': r['minimum_capped'], f'{g}_penetration_poses': r['penetration_poses_max'], f'{g}_status': r['status']})
            writer.writerow(item)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('urdf', 'physics', 'visual', 'distance', 'output'):
        parser.add_argument(f'--{name}', type=Path, required=True)
    parser.add_argument('--policy', type=Path, default=Path('configs/collision_policy.yaml'))
    parser.add_argument('--require-ready', action='store_true', help='Exit nonzero if unresolved pairs or active home/gripper violations remain')
    args = parser.parse_args()
    from .collision_audit import audit
    paths = {k: getattr(args, k) for k in ('urdf', 'physics', 'visual')}
    review_path = args.output.with_suffix('.review.csv')
    if args.output.exists() or review_path.exists() or args.output.resolve() in {Path(x).resolve() for x in (*paths.values(), args.distance, args.policy)} or args.output.resolve() == review_path.resolve():
        parser.error('Use a fresh JSON output path')
    inv = audit(**paths)
    report = read_json(args.distance)
    records = validate_report(inv, report, paths)
    policy = CollisionPolicy.load(args.policy, inv['physics']['pairs'])
    if any(d.margin_m is not None and d.margin_m >= report['cutoff_m'] for d in policy.decisions.values()):
        raise ValueError('Distance cutoff must exceed all active margins')
    rows = characterize(policy, records)
    summary = summarize(rows)
    summary['review_pair_count'] = sum(r['source_policy'] in REVIEW for r in rows)
    summary['active_filtered_clearance_count'] = sum(r['category'] == 'clearance' and not r['native_filter_eligible'] for r in rows)
    summary['functional_contact_count'] = summary['categories'].get('functional_contact', 0)
    result = dict(schema_version=1, validation_passed=True, inputs={k: dict(path=str(v), sha256=digest(v)) for k, v in dict(paths, policy=args.policy, distance=args.distance).items()}, summary=summary, pairs=rows,
                  note='Offline policy validation against saved sampled minima. Source files and reports are hashed now, not at original distance-query time. No physical filters changed; no continuous or hardware safety guarantee. Unresolved pairs block controller use.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    write_review_csv(review_path, rows)
    print('Policy schema / pair coverage: PASS')
    print('Categories:', summary['categories'])
    print('Mechanical/fixed audit review pairs:', summary['review_pair_count'])
    print('Active clearance pairs filtered by native contacts:', summary['active_filtered_clearance_count'])
    for group in GROUPS:
        print(f'{group}: {summary["pair_status_counts"][group]}')
    for row in rows:
        if row['groups']['home']['status'] in ('violated', 'unknown') or row['groups']['gripper']['status'] in ('violated', 'unknown'):
            print('CLEARANCE REVIEW:', ' <-> '.join(row['pair']), f"home={row['groups']['home']['minimum_or_lower_bound_m']*1000:.3f} mm", f"gripper={row['groups']['gripper']['minimum_or_lower_bound_m']*1000:.3f} mm", f"margin={row['margin_m']*1000:.3f} mm")
    print('Policy ready for sampled home/gripper:', summary['policy_ready_for_sampled_home_and_gripper'])
    print('Planning safety: NOT validated')
    print('Report:', args.output)
    print('Review:', review_path)
    return int(args.require_ready and not summary['policy_ready_for_sampled_home_and_gripper'])


if __name__ == '__main__':
    raise SystemExit(main())
