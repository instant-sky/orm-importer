import datetime
import math
import os
import socket
from collections import defaultdict
from typing import Any, List, Optional
from urllib.request import Request

import networkx as nx
import overpy
from orm_importer.local_source import load_from_osm_file
from orm_importer.utils import (dist_edge, edge_attributes_from_tags,
                                get_additional_signals,
                                get_opposite_edge_pairs,
                                get_signal_classification_number,
                                get_signal_direction, get_signal_function,
                                get_signal_kind, get_signal_name,
                                get_signal_states, is_end_node, is_same_edge,
                                is_signal, is_switch, merge_edges)
from overpy import Node as OverpyNode
from overpy.exception import (DataIncomplete, OverpassBadRequest,
                               OverPyException)

from yaramo import model
from yaramo.edge import Edge
from yaramo.geo_node import Wgs84GeoNode
from yaramo.topology import Topology


# tried in order; the first entry can be overridden via the OVERPASS_URL env var
# or the overpass_url argument of ORMImporter
OVERPASS_URLS = [
    "https://osm.hpi.de/overpass/api/interpreter",
    "https://overpass-api.de/api/interpreter",
]


def create_overpass_with_url(url: str | None = None) -> overpy.Overpass:
    if url is None:
        url = os.environ.get("OVERPASS_URL", OVERPASS_URLS[0])
    req = Request(url)
    req.add_header('Content-Type', 'application/x-www-form-urlencoded; charset=UTF-8')
    # overpass-api.de rejects generic user agents (e.g. Python-urllib) with 406
    req.add_header('User-Agent', 'orm-importer/yaramo (railway topology import, HPI)')
    # overpy retries 429/504 ("Server load too high") itself
    return overpy.Overpass(url=req, max_retry_count=2, retry_timeout=30)  # type: ignore  # openurl() accepts Request


class ORMImporter:
    def __init__(self, overpass_url: str | None = None, osm_file: str | None = None):
        """
        :param osm_file: local OSM file (e.g. data/germany-railway.osm.pbf) to read
            instead of querying Overpass. Requires osmium-tool.
        """
        self.graph = None
        self.osm_file = osm_file
        self.top_nodes: list[OverpyNode] = []
        self.node_data: dict[str, OverpyNode] = {}
        self.ways: dict[str, List[overpy.Way]] = defaultdict(list)
        self.paths: dict[tuple[Optional[Any], Optional[Any]], List[List]] = defaultdict(list)
        self._crossing_pairings: dict[int, dict[int, int]] = {}
        first_url = overpass_url or os.environ.get("OVERPASS_URL", OVERPASS_URLS[0])
        self.overpass_urls = [first_url] + [u for u in OVERPASS_URLS if u != first_url]
        self.api = create_overpass_with_url(first_url)
        self.topology = Topology()

        print("orm_importer built")
        print(osm_file or first_url)

    def _get_track_objects(self, polygon: str, railway_option_types: list[str], date: datetime.datetime):
        if self.osm_file is not None:
            if date is not None:
                print("date is ignored for local OSM files, use a dated snapshot file instead")
            return load_from_osm_file(self.osm_file, polygon, railway_option_types)
        query_parts = ""
        for _type in railway_option_types:
            query_parts = (
                query_parts
                + f'way["railway"="{_type}"](poly: "{polygon}");node(w);'#(poly: "{polygon}");'
            )
        date_prefix = f'[date:"{date.strftime("%Y-%m-%dT%H:%M:%SZ")}"];' if date is not None else ""
        query = f"[timeout:180]{date_prefix}({query_parts});out body;"
        print(query)
        return self._query_api(query)

    def _query_api(self, query):
        last_error: Exception | None = None
        for url in self.overpass_urls:
            api = create_overpass_with_url(url)
            # overpy has no timeout parameter; an overloaded server may accept the
            # connection and never answer, so bound socket reads above [timeout:180]
            previous_timeout = socket.getdefaulttimeout()
            socket.setdefaulttimeout(240)
            try:
                result = api.query(query)
            except OverpassBadRequest:
                raise  # broken query, other servers won't accept it either
            except (OverPyException, OSError) as e:  # OSError covers URLError and TimeoutError
                print(f"Overpass query on {url} failed: {e!r}")
                last_error = e
                continue
            finally:
                socket.setdefaulttimeout(previous_timeout)
            # resolve_missing=True later queries through result.api, so keep the working server
            self.api = api
            print(f"Overpass query on {url} succeeded: {result}")
            return result
        raise RuntimeError("All Overpass servers failed") from last_error

    def _build_graph(self, track_objects):
        graph = nx.Graph()
        way: overpy.Way
        for way in track_objects.ways:
            # print(way.tags)
            previous_node = None
            for idx, node_id in enumerate(way._node_ids):
                try:
                    node = track_objects.get_node(node_id)
                    self.node_data[node_id] = node
                    self.ways[str(node_id)].append(way)
                    graph.add_node(node.id)
                    if previous_node:
                        graph.add_edge(previous_node.id, node.id, tags=way.tags)
                    previous_node = node
                except overpy.exception.DataIncomplete:
                    continue
        return graph

    def _get_next_top_node(self, node, edge: "tuple[str, str]", path, common_tags: dict | None = None):
        node_to_id = edge[1]
        node_to = self.node_data[node_to_id]
        edge_tags = self.graph[edge[0]][edge[1]]["tags"]
        if common_tags is None:
            common_tags = edge_tags.copy()
        common_tag_keys = edge_tags.keys() & common_tags.keys()
        for key in common_tags.copy():
            if key not in common_tag_keys:
                removed_key = common_tags.pop(key, None)
                if removed_key is not None:
                    print(f"Key {key} is not present in all parts of the path {path}.")

        for key in common_tag_keys:
            if not (key in edge_tags and key in common_tags): # should not be reachable?
               print(f"Key {key}, not in all edges of path {path}") 
            elif edge_tags[key] != common_tags[key]:
                removed_key = common_tags.pop(key, None)
                if removed_key is not None:
                    print(f"Different values for {key} ({edge_tags[key]} vs {removed_key}) along the path {path}")

        if node_to in self.top_nodes:
            return node_to, path, common_tags

        path.append(node_to_id)

        if self.graph.degree(node_to_id) == 0:
            return None, path, common_tags

        distinct_edges = [e for e in self.graph.edges(node_to_id) if not is_same_edge(e, edge)]
        if not distinct_edges:
            raise Exception(f"Could not determine next edge to follow for node {node_to_id}.")
        if len(distinct_edges) == 3:
            # Railway crossing or slip switch (degree 4). Continue on the track paired with the
            # one we came from. The pairing is fixed per node, so walking in the opposite
            # direction takes the same route and no duplicate edges are created.
            partner = self._crossing_pairing(node_to_id)[node.id]
            return self._get_next_top_node(node_to, (node_to_id, partner), path, common_tags)
        if len(distinct_edges) != 1:
            # Fallback for nodes with an even higher degree. We can try to find the correct edge by
            # checking in which direction the way that we are on continues
            ways_a = set(self.ways[str(node.id)])
            ways_b = set(self.ways[str(node_to_id)])
            common_ways = ways_a.intersection(ways_b)
            if len(common_ways) == 1:
                way = common_ways.pop()
                for candidate in distinct_edges:
                    if candidate[0] in way._node_ids and candidate[1] in way._node_ids:
                        return self._get_next_top_node(node_to, candidate, path, common_tags)
            # The way we are on ends here (e.g. slip switches or crossings where the ways are
            # split at the crossing node), so continue on the straightest edge instead
            next_edge = self._straightest_edge(node, node_to, distinct_edges)
            print(
                f"Ambiguous continuation at node {node_to_id} "
                f"({len(distinct_edges)} candidates), following straightest edge {next_edge}."
            )
            return self._get_next_top_node(node_to, next_edge, path, common_tags)

        next_edge = distinct_edges[0]
        return self._get_next_top_node(node_to, next_edge, path, common_tags)

    @staticmethod
    def _bearing(a, b) -> float:
        # planar approximation, good enough for the short distances between OSM nodes
        cos_lat = math.cos(math.radians(float(a.lat)))
        return math.atan2(float(b.lat - a.lat), float(b.lon - a.lon) * cos_lat)

    @staticmethod
    def _angle_diff(a: float, b: float) -> float:
        diff = a - b
        return abs(math.atan2(math.sin(diff), math.cos(diff)))

    def _crossing_pairing(self, node_id) -> dict:
        """For a node with exactly 4 neighbours (crossing, slip switch), split the neighbours
        into two pairs that are passed straight through. Returns neighbour -> paired neighbour.
        Prefers an OSM way passing through the node, otherwise the straightest pairing."""
        if node_id in self._crossing_pairings:
            return self._crossing_pairings[node_id]
        neighbours = list(self.graph.neighbors(node_id))
        center = self.node_data[node_id]
        pairing = None
        for way in self.ways[str(node_id)]:
            ids = way._node_ids
            for idx in range(1, len(ids) - 1):
                if ids[idx] == node_id and ids[idx - 1] in neighbours and ids[idx + 1] in neighbours:
                    pair = (ids[idx - 1], ids[idx + 1])
                    rest = [n for n in neighbours if n not in pair]
                    pairing = (pair, tuple(rest))
                    break
            if pairing:
                break
        if pairing is None:
            bearings = {n: self._bearing(center, self.node_data[n]) for n in neighbours}
            a, b, c, d = neighbours
            candidates = [((a, b), (c, d)), ((a, c), (b, d)), ((a, d), (b, c))]

            def total_deviation(candidate):
                # deviation from going straight through, i.e. from bearings 180 degrees apart
                return sum(math.pi - self._angle_diff(bearings[x], bearings[y]) for x, y in candidate)

            pairing = min(candidates, key=total_deviation)
        result = {}
        for x, y in pairing:
            result[x], result[y] = y, x
        self._crossing_pairings[node_id] = result
        return result

    def _straightest_edge(self, node_from, node_via, candidates):
        """Return the candidate edge (starting at node_via) that deviates least from the
        direction node_from -> node_via."""
        in_angle = self._bearing(node_from, node_via)
        return min(
            candidates,
            key=lambda c: self._angle_diff(self._bearing(node_via, self.node_data[c[1]]), in_angle),
        )

    def _add_geo_nodes(self, path, top_edge: Edge):
        for idx, node_id in enumerate(path):
            node = self.node_data[node_id]
            if idx == 0 or is_signal(node, self.graph):
                continue
            top_edge.intermediate_geo_nodes.append(
                Wgs84GeoNode(node.lat, node.lon, data_source="osm")
            )

    def _add_signals(self, path, edge: model.Edge, node_before, node_after):
        # append node and next_tope_node to path as they could also be signals (e.g. buffer stop)
        for node_id in [int(edge.node_a.name), *path, int(edge.node_b.name)]:
            node = self.node_data[node_id]
            if is_signal(node, self.graph):
                signal_geo_node = Wgs84GeoNode(node.lat, node.lon, data_source="osm")
                signal = model.Signal(
                    edge=edge,
                    distance_edge=edge.node_a.geo_node.get_distance_to_other_geo_node(
                        signal_geo_node
                    ),
                    side_distance=dist_edge(node_before, node_after, node),
                    direction=get_signal_direction(
                        edge, self.ways, path, node.tags["railway:signal:direction"]
                    ),
                    function=get_signal_function(node),
                    kind=get_signal_kind(node),
                    supported_states=get_signal_states(node.tags),
                    name=get_signal_name(node),
                    classification_number=get_signal_classification_number(node),
                )
                signal.additional_signals = get_additional_signals(node)
                edge.signals.append(signal)
                self.topology.add_signal(signal)

    def _get_edge_speed(self, edge: Edge):
        ways_a = set(self.ways[edge.node_a.name])
        ways_b = set(self.ways[edge.node_b.name])
        common_ways = ways_a.intersection(ways_b)
        if len(common_ways) != 1:
            # The default 160 is arbitrary and set, so the following steps produce working output.
            return 160
        maxspeed = common_ways.pop().tags.get("maxspeed", None)
        # The default 160 is arbitrary and set, so the following steps produce working output.
        return int(maxspeed) if maxspeed else 160

    def _should_add_edge(self, node_a: model.Node, node_b: model.Node, path: list[int]):
        edge_not_present = not self.topology.get_edge_by_nodes(node_a, node_b)
        if edge_not_present:
            return True
        reversed_path = list(reversed(path))
        present_paths = self.paths[(node_a, node_b)] + self.paths[(node_b, node_a)]
        return path not in present_paths and reversed_path not in present_paths

    def run(self, polygon, railway_option_types: list[str] = None, date: datetime.datetime | None = None):
        if railway_option_types is None:
            railway_option_types = ["rail"]
        track_objects = self._get_track_objects(polygon, railway_option_types, date)
        self.graph = self._build_graph(track_objects)

        # ToDo: Check whether all edges really link to each other in ORM or if there might be
        #  edges missing for nodes that are just a few cm from each other
        # Only nodes with max 1 edge or that are a switch can be top nodes
        for node_id in self.graph.nodes:
            node = self.node_data[node_id]
            if is_end_node(node, self.graph) or is_switch(node, self.graph):
                self.top_nodes.append(node)

        for node in self.top_nodes:
            lat, lon = node.lat, node.lon
            export_node = model.Node(
                name=node.id, turnout_side=node.tags.get("railway:turnout_side", None)
            )
            export_node.geo_node = model.Wgs84GeoNode(lat, lon, data_source="osm")
            self.topology.add_node(export_node)

        # DFS-Like to create top and geo edges
        for node in self.top_nodes:
            for edge in self.graph.edges(node.id):
                next_top_node, path, tags = self._get_next_top_node(node, edge, [])
                # Only add geo objects that are on the path between two top nodes
                if next_top_node and next_top_node != node:
                    node_a = next(
                        (n for n in self.topology.nodes.values() if n.name == str(node.id)),
                        None,
                    )
                    node_b = next(
                        (
                            n
                            for n in self.topology.nodes.values()
                            if n.name == str(next_top_node.id)
                        ),
                        None,
                    )
                    if node_a and node_b and self._should_add_edge(node_a, node_b, path):
                        self.paths[(node_a, node_b)].append(path)
                        current_edge = model.Edge(node_a, node_b, **edge_attributes_from_tags(tags))
                        if current_edge not in node_a.connected_edges:
                            node_a.connected_edges.append(current_edge)
                        if current_edge not in node_b.connected_edges:
                            node_b.connected_edges.append(current_edge)
                        self.topology.add_edge(current_edge)
                        self._add_geo_nodes(path, current_edge)
                        current_edge.update_length()
                        if current_edge.maximum_speed is None:
                            current_edge.maximum_speed = self._get_edge_speed(current_edge)
                        # self._add_signals(path, current_edge, node, next_top_node)
        
        print("all top and geo nodes created")

        nodes_to_remove = []
        nodes_to_add = []
        for node in self.topology.nodes.values():
            # check for crossing-switches
            if len(node.connected_nodes) == 4:
                # identfy all 4 edges
                connected_edges = [
                    e for e in self.topology.edges.values() if e.node_a == node or e.node_b == node
                ]

                # merge edges, this means removing the switch and
                # allowing only one path for each origin
                edge_pair_1, edge_pair_2 = get_opposite_edge_pairs(connected_edges, node)
                new_edge_1 = merge_edges(*edge_pair_1, node)
                new_edge_2 = merge_edges(*edge_pair_2, node)
                self.topology.add_edge(new_edge_1)
                self.topology.add_edge(new_edge_2)

                # delete old edges
                for e in connected_edges:
                    self.topology.edges.pop(e.uuid)

                # delete crossing node
                nodes_to_remove.append(node)

            # checking for switches with missing connection
            if len(node.connected_nodes) == 2:
                # query overpass again for the next node on the way that is incomplete
                # this happens when the third node is outside the bounding box
                substitute_found = False
                for way in self.ways[node.name]:
                    try:
                        way.get_nodes()
                    except DataIncomplete:
                        nodes = way.get_nodes(resolve_missing=True)
                        for candidate in nodes:
                            # we are only interested in nodes outside the
                            # bounding box as every node that has been
                            # previously known was already visited as
                            # part of the graph
                            if (
                                candidate.id != int(node.name)
                                and candidate.id not in self.node_data.keys()
                            ):
                                substitute_found = True
                                new_node = model.Node()
                                new_node.geo_node = Wgs84GeoNode(
                                    candidate.lat, candidate.lon, data_source="osm"
                                ).to_dbref()
                                new_edge = Edge(node, new_node, **edge_attributes_from_tags(way.tags))
                                if new_edge.maximum_speed is None:
                                    new_edge.maximum_speed = 160
                                new_edge.update_length()
                                if new_edge not in node.connected_edges:
                                    node.connected_edges.append(new_edge)
                                if new_edge not in new_node.connected_edges:    
                                    new_node.connected_edges.append(new_edge)
                                nodes_to_add.append(new_node)
                                self.topology.add_edge(new_edge)
                                break
                if not substitute_found:
                    # if no substitute was found, the third node seems to be inside the bounding box
                    # this can happen when a node is connected to the same node twice (e.g.
                    # station on lines with only one track). WARNING: this produced weird
                    # results in the past. It should be okay to do it after the check above.
                    connected_edges = [
                        e
                        for e in self.topology.edges.values()
                        if e.node_a == node or e.node_b == node
                    ]
                    new_edge = merge_edges(connected_edges[0], connected_edges[1], node)
                    self.topology.add_edge(new_edge)
                    for e in connected_edges:
                        self.topology.edges.pop(e.uuid)
                    nodes_to_remove.append(node)

        for node in nodes_to_remove:
            self.topology.nodes.pop(node.uuid)

        for node in nodes_to_add:
            self.topology.add_node(node)

        return self.topology
