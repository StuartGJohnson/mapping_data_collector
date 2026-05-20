from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class TopicSpec:
    name: str
    type: str
    sample_count: int = 1


def load_topic_specs(config_file, scan_sample_count=1):
    path = Path(config_file).expanduser()
    with path.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}

    specs = []
    for item in data.get('topics', []):
        name = item['name']
        sample_count = int(item.get('sample_count', 1))
        if name == '/scan':
            sample_count = int(scan_sample_count)
        specs.append(
            TopicSpec(
                name=name,
                type=item['type'],
                sample_count=max(1, sample_count),
            )
        )

    if not specs:
        raise ValueError(f'No topics configured in {path}')
    return specs
