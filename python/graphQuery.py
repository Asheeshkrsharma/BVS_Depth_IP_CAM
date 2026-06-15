class TransformationGraph:
    def __init__(self, graph):
        self.transformations = {}
        for edge in graph:
            path = graph[edge]
            for i in range(len(path) - 1):
                from_node, to_node = path[i], path[i+1]
                key = (from_node, to_node)
                if i == 0:
                    self.transformations[key] = key
                else:
                    prev_key = (path[i-1], from_node)
                    if key not in self.transformations:
                        self.transformations[key] = [prev_key, key]
                        
    def get_transformation(self, from_node, to_node):
        if from_node == to_node:
            return None
        
        key = (from_node, to_node)
        if key in self.transformations:
            return self.transformations[key]
        
        # Check if there's a path between the nodes
        result = []
        for node in self.transformations:
            if node[0] == from_node and node[1] != to_node:
                path = self.get_transformation(node[1], to_node)
                if path is not None:
                    if isinstance(path, list):
                        result.extend(path)
                        result.extend(self.transformations[node])
                    else:
                        result = [self.transformations[node], path]
                    return result
        
        return None

import unittest

class TestTransformGraph(unittest.TestCase):

    def test_empty_graph(self):
        print("Testing empty graph")
        graph = {}
        transform_graph = TransformationGraph(graph)
        self.assertEqual(transform_graph.get_transformation('2m', '3s'), None)

    def test_single_node_graph(self):
        print("Testing single node graph")
        graph = {'2m': ['2m']}
        transform_graph = TransformationGraph(graph)
        self.assertEqual(transform_graph.get_transformation('2m', '2m'), None)

    def test_no_path_between_nodes(self):
        print("Testing no path between nodes")
        graph = {('2m', '1s'): ['2m'], ('1s', '3s'): ['3s']}
        transform_graph = TransformationGraph(graph)
        self.assertEqual(transform_graph.get_transformation('2m', '3s'), None)

    def test_multiple_paths_between_nodes(self):
        print("Testing multiple paths between nodes")
        graph = {('2m', '1s'): ['2m', '1s'], ('2m', '3s'): ['2m', '1s', '3s'], ('1s', '3s'): ['1s', '3s']}
        transform_graph = TransformationGraph(graph)
        self.assertEqual(transform_graph.get_transformation('2m', '3s'), [('2m', '1s'), ('1s', '3s')])

    def test_transform_path_no_duplicates(self):
        print("Testing transform path no duplicates")
        graph = {('2m', '1s'): ['2m', '1s'], ('2m', '3s'): ['2m', '1s', '3s'], ('1s', '3s'): ['1s', '3s']}
        transformer = TransformationGraph(graph)
        expected = [('2m', '1s'), ('1s', '3s')]
        assert transformer.get_transformation('2m', '3s') == expected

    def test_transform_path_missing_edge(self):
        print("Testing transform path missing edge")
        graph = {('2m', '1s'): ['2m', '1s'], ('1s', '3s'): ['1s', '3s'], ('4s', '5s'): ['4s', '5s']}
        transformer = TransformationGraph(graph)
        path = ['2m', '1s', '3s']
        assert transformer.get_transformation('2m', '4s') == None

    def test_transform_path_multiplehops(self):
        print("Testing transform path multiple hops")
        graph = {('2m', '1s'): ['2m', '1s'], ('1s', '3s'): ['1s', '3s'], ('3s', '4s'): ['3s', '4s']}
        transformer = TransformationGraph(graph)
        expected = [('1s', '3s'), ('3s', '4s'), '2m', '1s']
        assert transformer.get_transformation('2m', '4s') == expected
if __name__ == "__main__":
  test = TestTransformGraph()
  test.test_empty_graph()
  test.test_single_node_graph()
  test.test_no_path_between_nodes()
  test.test_multiple_paths_between_nodes()
  test.test_transform_path_no_duplicates()
  test.test_transform_path_missing_edge()
  test.test_transform_path_multiplehops()
  print("All tests passed")