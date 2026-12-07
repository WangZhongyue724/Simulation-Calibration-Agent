"""Load, validate, and enforce the frozen calibration parameter registry."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
from typing import Any, Mapping, Sequence

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_REGISTRY = ROOT / 'configs/calibration/parameter_registry.json'


class RegistryViolation(ValueError):
    """Raised when a proposed calibration action violates registry rules or redlines."""


def file_sha256(path: Path) -> str:
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def action_fingerprint(action_type: str, params: Mapping[str, Any]) -> str:
    payload = json.dumps(
        {'action_type': action_type, 'params': dict(sorted(params.items()))},
        sort_keys=True,
        ensure_ascii=False,
    )
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()[:16]


@dataclass(frozen=True)
class ParameterRegistry:
    path: Path
    sha256: str
    protocol_sha256: str
    scenario_id: str
    redlines: Mapping[str, Any]
    stage_precedence: tuple[str, ...]
    parameters: Mapping[str, Mapping[str, Any]]
    relationships: Mapping[str, Any]

    def get_param(self, param_id: str) -> Mapping[str, Any]:
        if param_id not in self.parameters:
            raise RegistryViolation(f'Unknown parameter: {param_id}')
        return self.parameters[param_id]

    def bo_coupling_group(self, group_id: str = 'longitudinal_discharge_core') -> tuple[str, ...]:
        for group in self.relationships.get('bo_coupling_groups', []):
            if group['group_id'] == group_id:
                return tuple(group['params'])
        raise RegistryViolation(f'Unknown BO coupling group: {group_id}')

    def _check_value(self, spec: Mapping[str, Any], value: Any) -> None:
        ptype = spec['type']
        if ptype == 'boolean':
            if not isinstance(value, bool) or value not in spec['allowed_values']:
                raise RegistryViolation(f"{spec['param_id']} expects boolean in {spec['allowed_values']}, got {value!r}")
        elif ptype == 'enum':
            if value not in spec['allowed_values']:
                raise RegistryViolation(f"{spec['param_id']} expects one of {spec['allowed_values']}, got {value!r}")
        elif ptype == 'float':
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise RegistryViolation(f"{spec['param_id']} expects numeric value, got {value!r}")
            lo, hi = spec['bounds']
            if not (lo <= float(value) <= hi):
                raise RegistryViolation(f"{spec['param_id']}={value} outside bounds [{lo}, {hi}]")
        else:
            raise RegistryViolation(f"Unsupported parameter type: {ptype}")

    def validate_action(
        self,
        action_type: str,
        params: Mapping[str, Any],
        stage_gates_passed: Mapping[str, bool],
        failed_fingerprints: Sequence[str] = (),
        action_id: str | None = None,
    ) -> str:
        """Enforce redlines, conflicts, mutability, stage gates, bounds, and duplicate guards."""
        forbidden = set(self.redlines.get('forbidden_actions', []))
        if action_type in forbidden or (action_id and action_id in forbidden):
            raise RegistryViolation(f'Forbidden action blocked by redlines: {action_id or action_type}')

        conflicts = {item['action_id']: item for item in self.relationships.get('conflicts_and_exclusions', [])}
        if action_id and action_id in conflicts:
            policy = conflicts[action_id]['policy']
            raise RegistryViolation(f'Action {action_id} blocked by conflict policy: {policy}')

        if action_type == 'visual_keyframes':
            return action_fingerprint(action_type, params)

        if not params:
            raise RegistryViolation(f'Action {action_type} must declare at least one parameter')

        if action_type == 'single_factor_repair' and len(params) != 1:
            raise RegistryViolation(
                f'single_factor_repair must modify exactly 1 parameter, got {list(params)}'
            )

        for param_id, value in params.items():
            spec = self.get_param(param_id)
            mut = spec['mutability']
            if mut == 'fixed_after_audit':
                raise RegistryViolation(f'Parameter {param_id} is fixed_after_audit and cannot be modified')
            if action_type in ('bo_batch', 'sensitivity_sweep') and mut != 'bo_continuous':
                raise RegistryViolation(
                    f'Parameter {param_id} ({mut}) is not eligible for {action_type}'
                )
            if action_type == 'single_factor_repair' and mut not in (
                'single_factor_repair',
                'conditional_group_rule',
            ):
                raise RegistryViolation(
                    f'Parameter {param_id} ({mut}) cannot be modified via single_factor_repair'
                )

            # Enforce upstream stage gates
            for req_stage in spec.get('stage_gate', []):
                if not stage_gates_passed.get(req_stage, False):
                    raise RegistryViolation(
                        f'Stage gate {req_stage} not passed; cannot open {param_id} ({action_type})'
                    )

            # For BO batch, value can be a [lo, hi] sub-range or concrete value
            if action_type in ('bo_batch', 'sensitivity_sweep') and isinstance(value, (list, tuple)) and len(value) == 2:
                lo, hi = float(value[0]), float(value[1])
                spec_lo, spec_hi = spec['bounds']
                if lo >= hi or lo < spec_lo or hi > spec_hi:
                    raise RegistryViolation(
                        f'Sub-range [{lo}, {hi}] for {param_id} exceeds registry bounds [{spec_lo}, {spec_hi}]'
                    )
            else:
                self._check_value(spec, value)

        fp = action_fingerprint(action_type, params)
        if fp in set(failed_fingerprints):
            raise RegistryViolation(f'Duplicate rejected action blocked (fingerprint={fp})')
        return fp


def load_registry(
    registry_path: Path = DEFAULT_REGISTRY,
    expected_protocol_sha256: str | None = None,
) -> ParameterRegistry:
    path = Path(registry_path).resolve()
    data = json.loads(path.read_text('utf-8'))
    digest = file_sha256(path)
    proto_sha = data.get('protocol_sha256')
    if not proto_sha:
        raise RegistryViolation('Registry missing protocol_sha256')
    if expected_protocol_sha256 and proto_sha != expected_protocol_sha256:
        raise RegistryViolation(
            f'Registry protocol_sha256 ({proto_sha}) != expected ({expected_protocol_sha256})'
        )
    params = {}
    for item in data.get('parameters', []):
        pid = item['param_id']
        if pid in params:
            raise RegistryViolation(f'Duplicate param_id in registry: {pid}')
        params[pid] = item
    return ParameterRegistry(
        path=path,
        sha256=digest,
        protocol_sha256=proto_sha,
        scenario_id=data['scenario_id'],
        redlines=data.get('redlines', {}),
        stage_precedence=tuple(data.get('stage_precedence', [])),
        parameters=params,
        relationships=data.get('relationships', {}),
    )
