"""Backend-neutral planning policy. Never changes physics contact filters."""
from dataclasses import dataclass, asdict
from pathlib import Path
from math import isfinite
import json

SENSORS = {'front_camera', 'wrist_camera', 'lidar'}
CAMERAS = {'front_camera', 'wrist_camera'}
REVIEW = {'review_fixed_clearance', 'review_mechanical_pair'}


def pair_key(a, b):
    if not isinstance(a, str) or not isinstance(b, str) or not a or not b or a == b:
        raise ValueError('Expected two distinct geometry IDs')
    return tuple(sorted((a, b)))


def key(record):
    return pair_key(record['geom_a'], record['geom_b'])


def margin(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not isfinite(value) or value < 0:
        raise ValueError(f'Invalid clearance margin: {value}')
    return float(value)


def index_pairs(records):
    result = {}
    for row in records:
        k = key(row)
        if k in result:
            raise ValueError(f'Duplicate geometry pair {k}')
        result[k] = row
    return result


@dataclass(frozen=True)
class PairDecision:
    pair: tuple
    category: str
    margin_m: float | None
    reason: str
    native_filter_eligible: bool
    source_policy: str
    proposal: str | None = None
    proposal_reason: str | None = None

    def to_dict(self):
        return asdict(self)


class CollisionPolicy:
    """Geometry ID based policy; names are independent of compiled geometry indices.

    Unresolved is not permitted. Functional contact is not a physics exemption.
    Approved mechanical exemptions affect planning only.
    """
    def __init__(self, config, pairs):
        if config.get('schema_version') != 1:
            raise ValueError('Unsupported collision policy schema')
        self.pairs = index_pairs(pairs)
        self.defaults = {name: margin(config['margins_m'][name]) for name in ('self_collision', 'sensor', 'environment', 'fixed_camera')}
        self.overrides = self._rules(config.get('clearance_overrides', []))
        self.reviews = self._rules(config.get('review_decisions', []))
        if self.overrides.keys() & self.reviews.keys():
            raise ValueError('Conflicting override and review decision')
        for k, r in self.overrides.items():
            margin(r['margin_m'])
            if self.pairs[k]['policy'] not in ('check_clearance', 'check_sensor_clearance'):
                raise ValueError(f'Override must refer to active clearance pair: {k}')
        for k, r in self.reviews.items():
            p = self.pairs[k]
            if p['policy'] not in REVIEW:
                raise ValueError(f'Cannot exempt or review an active protected/functional pair: {k}')
            if r['status'] not in ('proposed', 'approved') or r['decision'] not in ('mechanical_overlap', 'clearance'):
                raise ValueError(f'Invalid review decision: {k}')
            if r['decision'] == 'clearance':
                margin(r['margin_m'])
            elif 'margin_m' in r:
                raise ValueError(f'Exemption cannot carry clearance margin: {k}')
            if r['status'] == 'approved' and not str(r.get('reviewed_by', '')).strip():
                raise ValueError(f'Approved decision requires reviewed_by: {k}')
        self.decisions = {k: self._resolve(k, p) for k, p in self.pairs.items()}

    @classmethod
    def load(cls, path, pairs):
        # The supplied YAML is JSON-compatible; standard-library only. Conventional YAML also supported.
        raw = Path(path).read_text()
        try:
            config = json.loads(raw)
        except json.JSONDecodeError:
            import yaml
            config = yaml.safe_load(raw)
        return cls(config, pairs)

    def _rules(self, rows):
        result = {}
        for r in rows:
            k = pair_key(*r['pair'])
            if k not in self.pairs or k in result:
                raise ValueError(f'Unknown or duplicate policy rule: {k}')
            if not isinstance(r.get('reason'), str) or not r['reason'].strip():
                raise ValueError(f'Missing policy justification: {k}')
            result[k] = r
        return result

    def _resolve(self, k, p):
        source, cats = p['policy'], set(p['categories'])
        proposal = self.reviews.get(k)
        def result(category, m, reason):
            return PairDecision(k, category, m, reason, p['native_filter_eligible'], source, proposal['decision'] if proposal else None, proposal['reason'] if proposal else None)
        if source == 'allow_wheel_floor':
            if cats != {'wheel', 'environment'} or 'world:floor' not in k:
                raise ValueError(f'Unexpected functional contact: {k}')
            return result('functional_contact', None, 'Wheel-floor support and traction; preserve physics')
        if source in REVIEW:
            if proposal and proposal['status'] == 'approved':
                if proposal['decision'] == 'mechanical_overlap':
                    return result('mechanical_overlap', None, proposal['reason'])
                return result('clearance', margin(proposal['margin_m']), proposal['reason'])
            if source == 'review_fixed_clearance' and cats & CAMERAS and not proposal:
                # Rigid non-interface camera components are checked, not excluded.
                return result('clearance', self.defaults['fixed_camera'], 'Non-interface fixed camera pair; provisional static clearance')
            return result('unresolved', None, 'Explicit mechanical review required; not allowed')
        if source not in ('check_clearance', 'check_sensor_clearance'):
            raise ValueError(f'Unknown source policy: {source}')
        if k in self.overrides:
            r = self.overrides[k]
            return result('clearance', margin(r['margin_m']), r['reason'])
        m = max(self.defaults['self_collision'], self.defaults['sensor'] if cats & SENSORS else 0., self.defaults['environment'] if 'environment' in cats else 0.)
        return result('clearance', m, 'Default clearance by geometry categories')

    def decision(self, a, b):
        return self.decisions[pair_key(a, b)]

    def require_resolved(self):
        unresolved = [k for k, d in self.decisions.items() if d.category == 'unresolved']
        if unresolved:
            raise ValueError(f'{len(unresolved)} unresolved pairs; policy not ready for controller use')

    def clearance_pairs(self, require_resolved=True):
        if require_resolved:
            self.require_resolved()
        return [d for d in self.decisions.values() if d.category == 'clearance']


def assess_distance(decision, distance, capped=False):
    """Conservative status for a signed distance or a capped lower bound."""
    if not isfinite(distance):
        raise ValueError('Non-finite distance')
    if decision.category == 'unresolved':
        return 'unresolved'
    if decision.category != 'clearance':
        return 'not_constrained'
    if distance >= decision.margin_m:
        return 'satisfied'
    if capped:
        return 'unknown'
    return 'violated'
