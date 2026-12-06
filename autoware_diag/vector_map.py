"""Parse the supported Lanelet2 features without exporting private map geometry."""
from __future__ import annotations

import os
from collections import Counter
from dataclasses import dataclass
from math import dist, isfinite
from xml.etree import ElementTree as ET

from .errors import INVALID_PARAMS, AnalysisError

MAX_MAP_BYTES = 64 * 1024 * 1024
TRUE_VALUES = {'1', 'yes', 'true'}
HIGH_PRIORITY_VALUES = TRUE_VALUES | {'high_priority'}
VEHICLE_SUBTYPES = {'road', 'highway', 'bus_lane', 'emergency_lane', 'play_street', 'exit'}
LANE_SUBTYPES = VEHICLE_SUBTYPES | {'walkway', 'shared_walkway', 'crosswalk', 'bicycle_lane', 'stairs', 'road_shoulder'}
TWO_WHEELER_AREA_TYPES = {'two_wheeler_parking_area', 'two_wheeler_praking_area'}
MARKINGS = {'solid', 'solid_solid', 'dashed', 'dashed_dashed', 'dashed_solid', 'solid_dashed'}
Point = tuple[float, float]
Bounds = tuple[float, float, float, float]


@dataclass(frozen=True)
class Way:
    points: tuple[Point, ...]
    elevations: tuple[float | None, ...]
    bounds: Bounds
    area: bool
    height: float | None


@dataclass(frozen=True)
class Lane:
    polygon: tuple[Point, ...]
    bounds: Bounds
    subtype: str
    vehicle: bool
    high_priority: bool
    traffic_rules: frozenset[str]


@dataclass(frozen=True)
class TrafficRule:
    lights: frozenset[str]
    stop_lines: frozenset[str]


@dataclass(frozen=True)
class VectorMap:
    lanes: list[Lane]
    boundaries: dict[str, dict[str, Way]]
    features: dict[str, dict[str, Way]]
    unusable_features: Counter
    traffic_rules: dict[str, TrafficRule]
    elevation_nodes: int

    def feature_counts(self):
        subtypes = Counter(lane.subtype for lane in self.lanes)
        return {
            'lanelets': dict(sorted(subtypes.items())),
            'motor_vehicle_lanelets': sum(lane.vehicle for lane in self.lanes),
            'high_priority_lanelets': sum(lane.high_priority for lane in self.lanes),
            'lanelet_boundary_markings': {name: len(ways) for name, ways in self.boundaries.items()},
            'nodes_with_elevation': self.elevation_nodes,
            'stations': len(self.features['station']),
            'two_wheeler_parking_areas': len(self.features['two_wheeler_parking_area']),
            'stop_lines': len(self.features['stop_line']),
            'traffic_light_bodies': len(self.features['traffic_light']),
            'traffic_light_bodies_with_elevation_and_height': sum(
                way.height is not None and all(z is not None for z in way.elevations)
                for way in self.features['traffic_light'].values()),
            'traffic_light_rules': len(self.traffic_rules),
            'traffic_light_rules_with_light_and_stop_line': sum(
                bool(rule.lights and rule.stop_lines) for rule in self.traffic_rules.values()),
            'lanelets_with_traffic_light_rules': sum(bool(lane.traffic_rules) for lane in self.lanes),
            'unusable_station_ways': self.unusable_features['station'],
            'unusable_two_wheeler_parking_areas': self.unusable_features['two_wheeler_parking_area'],
            'unusable_stop_lines': self.unusable_features['stop_line'],
            'unusable_traffic_light_bodies': self.unusable_features['traffic_light'],
        }


def _tags(element):
    return {tag.get('k'): tag.get('v', '') for tag in element.findall('tag')}


def xy(x, y):
    point = float(x), float(y)
    if not all(isfinite(v) and abs(v) < 1e8 for v in point):
        raise ValueError('Coordinates out of range')
    return point


def _finite(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if isfinite(number) else None


def _bounds(points):
    xs, ys = zip(*points)
    return min(xs), min(ys), max(xs), max(ys)


def _read_map(path):
    try:
        with path.open('rb') as stream:
            if os.fstat(stream.fileno()).st_size > MAX_MAP_BYTES:
                raise AnalysisError(INVALID_PARAMS, 'Selected .osm exceeds the 64 MiB input limit')
            raw = stream.read(MAX_MAP_BYTES + 1)
        # Lanelet2 OSM needs no DTD.
        if len(raw) > MAX_MAP_BYTES or b'\x00' in raw or b'<!DOCTYPE' in raw:
            raise AnalysisError(INVALID_PARAMS, 'Expected UTF-8 Lanelet2 OSM without a document type declaration')
        root = ET.fromstring(raw.decode('utf-8-sig'))
    except (OSError, ET.ParseError, UnicodeError) as exc:
        raise AnalysisError(INVALID_PARAMS, 'Unable to read the selected Lanelet2 OSM') from exc
    if root.tag != 'osm':
        raise AnalysisError(INVALID_PARAMS, 'Selected file is not Lanelet2 OSM')
    return root


def _motor_vehicle(tags, subtype):
    participants = {k: v for k, v in tags.items() if k and k.startswith('participant:')}
    if not participants:
        return not subtype or subtype in VEHICLE_SUBTYPES
    return any(v in TRUE_VALUES for k, v in participants.items()
               if k == 'participant:vehicle' or k.startswith('participant:vehicle:'))


def load_map(path):
    root = _read_map(path)
    nodes = {node.get('id'): _tags(node) for node in root.findall('node')}
    elevations = {key: _finite(tags.get('ele')) for key, tags in nodes.items()}
    ways = {way.get('id'): way for way in root.findall('way')}
    way_tags = {key: _tags(way) for key, way in ways.items()}
    parsed_ways = {}

    def read_way(key):
        if key not in parsed_ways:
            refs = tuple(node.get('ref') for node in ways[key].findall('nd'))
            points = tuple(xy(nodes[ref]['local_x'], nodes[ref]['local_y']) for ref in refs)
            tags = way_tags[key]
            area = (tags.get('area') in TRUE_VALUES or (len(refs) >= 4 and refs[0] == refs[-1]) or
                    tags.get('type', '').replace('-', '_') in TWO_WHEELER_AREA_TYPES)
            if len(set(points)) < (3 if area else 2):
                raise ValueError('Degenerate way')
            height = _finite(tags.get('height'))
            parsed_ways[key] = Way(points, tuple(elevations[ref] for ref in refs), _bounds(points), area,
                                   height if height is not None and height > 0 else None)
        return parsed_ways[key]

    features = {name: {} for name in ('station', 'stop_line', 'traffic_light', 'two_wheeler_parking_area')}
    unusable_features = Counter()
    for key, tags in way_tags.items():
        kind = tags.get('type', '').replace('-', '_')
        if kind in TWO_WHEELER_AREA_TYPES:
            kind = 'two_wheeler_parking_area'
        if kind not in features:
            continue
        try:
            features[kind][key] = read_way(key)
        except (KeyError, TypeError, ValueError):
            unusable_features[kind] += 1

    relations = [(relation, _tags(relation)) for relation in root.findall('relation')]
    rules = {}
    for relation, tags in relations:
        if tags.get('type') != 'regulatory_element' or tags.get('subtype') != 'traffic_light':
            continue
        refs = {'refers': set(), 'ref_line': set()}
        for member in relation.findall('member'):
            role = member.get('role')
            if member.get('type') == 'way' and role in refs:
                refs[role].add(member.get('ref'))
        rules[relation.get('id')] = TrafficRule(
            lights=frozenset(refs['refers'] & features['traffic_light'].keys()),
            stop_lines=frozenset(refs['ref_line'] & features['stop_line'].keys()),
        )

    lanes = []
    boundaries = {style: {} for style in (*sorted(MARKINGS), 'other')}
    for relation, tags in relations:
        if tags.get('type') != 'lanelet':
            continue
        sides = {}
        traffic_rules = set()
        try:
            for member in relation.findall('member'):
                role, kind, ref = member.get('role'), member.get('type'), member.get('ref')
                if role == 'regulatory_element' and kind == 'relation' and ref in rules:
                    traffic_rules.add(ref)
                if role not in ('left', 'right'):
                    continue
                if kind != 'way' or role in sides:
                    raise ValueError('Invalid Lanelet boundary')
                way = read_way(ref)
                sides[role] = way.points
                marking = way_tags[ref].get('subtype')
                boundaries[marking if marking in MARKINGS else 'other'][ref] = way
            left, right = sides['left'], sides['right']
        except (KeyError, TypeError, ValueError) as exc:
            raise AnalysisError(INVALID_PARAMS,
                                'Every lanelet needs two usable boundaries with explicit local_x/local_y') from exc
        if dist(left[0], right[-1]) + dist(left[-1], right[0]) < dist(left[0], right[0]) + dist(left[-1], right[-1]):
            right = right[::-1]
        polygon = left + right[::-1]
        subtype = tags.get('subtype', '')
        category = subtype or 'unspecified'
        if subtype and subtype not in LANE_SUBTYPES:
            category = 'other'
        lanes.append(Lane(
            polygon=polygon, bounds=_bounds(polygon), subtype=category,
            vehicle=_motor_vehicle(tags, subtype),
            high_priority=tags.get('high_priority', '').strip().casefold() in HIGH_PRIORITY_VALUES,
            traffic_rules=frozenset(traffic_rules),
        ))
    if not lanes:
        raise AnalysisError(INVALID_PARAMS, 'Selected OSM has no lanelet polygons')
    return VectorMap(lanes, boundaries, features, unusable_features, rules,
                     sum(z is not None for z in elevations.values()))
