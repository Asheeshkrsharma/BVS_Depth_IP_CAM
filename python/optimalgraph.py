import networkx as nx
import matplotlib.pyplot as plt
import numpy

def calcError(B, A2, n):
    err = A2 - B
    err = numpy.multiply(err, err)
    err = sum(err)
    rmse = numpy.round(numpy.sqrt(err / n), 4)
    return numpy.mean(rmse)
def calculate_transformation_error(R, T, points1, points2):
    transform = lambda A, R, T, s: s * (R * A.T) + numpy.tile(T, (1,))
    points1Transformed = transform(points1, R, T, 1).T
    error = calcError(points2, points1Transformed, points1.shape[0])
    return error
def visualize_graph(graph):
    pos = nx.spring_layout(graph)
    plt.figure(figsize=(10, 10))
    nx.draw(graph, pos, with_labels=True, font_size=10, node_size=500, node_color='skyblue', font_weight='bold')
    labels = nx.get_edge_attributes(graph, 'weight')
    nx.draw_networkx_edge_labels(graph, pos, edge_labels=labels, font_size=8)
    plt.show()
def rigid_transform_3D(A, B):
    assert len(A) == len(B)
    N = A.shape[0]
    # total points

    centroid_A = numpy.mean(A, axis=0)
    centroid_B = numpy.mean(B, axis=0)

    # centre the points
    AA = A - numpy.tile(centroid_A, (N, 1))
    BB = B - numpy.tile(centroid_B, (N, 1))
    
    # dot is matrix multiplication for array
    H = numpy.transpose(AA) * BB

    U, S, Vt = numpy.linalg.svd(H)

    R = Vt.T * U.T

    # special reflection case
    if numpy.linalg.det(R) < 0:
        # print("Reflection detected")
        Vt[2, :] *= -1
        R = Vt.T * U.T

    t = -R * centroid_A.T + centroid_B.T
    # print(t)
    return R, t

# def find_all_paths(G):
#     paths = {}
#     nodes = list(G.nodes)
#     for i in range(len(nodes)):
#         for j in range(i+1, len(nodes)):
#             source = nodes[i]
#             target = nodes[j]
#             try:
#                 path = nx.shortest_path(G, source=source, target=target)
#                 paths[(source, target)] = path
#             except nx.NetworkXNoPath:
#                 paths[(source, target)] = None
#     return paths

def find_all_paths(G):
    paths = {}
    nodes = list(G.nodes)
    for i in range(len(nodes)):
        for j in range(i+1, len(nodes)):
            source = nodes[i]
            target = nodes[j]
            try:
                path = nx.bellman_ford_path(G, source=source, target=target)
                paths[(source, target)] = path
            except nx.NetworkXNoPath:
              try:
                  path = nx.shortest_path(G, source=source, target=target)
                  paths[(source, target)] = path
              except nx.NetworkXNoPath:
                  paths[(source, target)] = []
    return paths

# Now find the minimum spanning tree
def minimum_spanning_tree(graph_list):
    min_weight = float("inf")
    optimal_graph = None
    for graph in graph_list:
        try:
            if graph.is_directed():
                mst = nx.minimum_spanning_arborescence(graph)
            else:
                mst = nx.minimum_spanning_tree(graph)

            # Create a new graph with the same nodes as the MST
            new_graph = nx.MultiDiGraph()
            new_graph.add_nodes_from(mst.nodes())

            # Copy over the custom attributes from the original graph to the new graph
            for u, v, data in mst.edges(data=True):
                # new_graph.add_edge(u, v, **graph.get_edge_data(u, v)[0])
                new_graph.add_edge(u, v, **data)

            # Update the optimal graph if the total weight of the new graph is smaller than the current minimum
            total_weight = sum(weight for _, _, weight in new_graph.edges(data='weight'))
            if total_weight < min_weight:
                min_weight = total_weight
                optimal_graph = new_graph
        except:
            # print(graph.edges(data=True))
            pass
    # return optimal_graph.to_undirected()
    return optimal_graph

def my_draw_networkx_edge_labels(
    G,
    pos,
    edge_labels=None,
    label_pos=0.5,
    font_size=10,
    font_color="k",
    font_family="sans-serif",
    font_weight="normal",
    alpha=None,
    bbox=None,
    horizontalalignment="center",
    verticalalignment="center",
    ax=None,
    rotate=True,
    clip_on=True,
    rad=0
):
    """Draw edge labels.

    Parameters
    ----------
    G : graph
        A networkx graph

    pos : dictionary
        A dictionary with nodes as keys and positions as values.
        Positions should be sequences of length 2.

    edge_labels : dictionary (default={})
        Edge labels in a dictionary of labels keyed by edge two-tuple.
        Only labels for the keys in the dictionary are drawn.

    label_pos : float (default=0.5)
        Position of edge label along edge (0=head, 0.5=center, 1=tail)

    font_size : int (default=10)
        Font size for text labels

    font_color : string (default='k' black)
        Font color string

    font_weight : string (default='normal')
        Font weight

    font_family : string (default='sans-serif')
        Font family

    alpha : float or None (default=None)
        The text transparency

    bbox : Matplotlib bbox, optional
        Specify text box properties (e.g. shape, color etc.) for edge labels.
        Default is {boxstyle='round', ec=(1.0, 1.0, 1.0), fc=(1.0, 1.0, 1.0)}.

    horizontalalignment : string (default='center')
        Horizontal alignment {'center', 'right', 'left'}

    verticalalignment : string (default='center')
        Vertical alignment {'center', 'top', 'bottom', 'baseline', 'center_baseline'}

    ax : Matplotlib Axes object, optional
        Draw the graph in the specified Matplotlib axes.

    rotate : bool (deafult=True)
        Rotate edge labels to lie parallel to edges

    clip_on : bool (default=True)
        Turn on clipping of edge labels at axis boundaries

    Returns
    -------
    dict
        `dict` of labels keyed by edge

    Examples
    --------
    >>> G = nx.dodecahedral_graph()
    >>> edge_labels = nx.draw_networkx_edge_labels(G, pos=nx.spring_layout(G))

    Also see the NetworkX drawing examples at
    https://networkx.org/documentation/latest/auto_examples/index.html

    See Also
    --------
    draw
    draw_networkx
    draw_networkx_nodes
    draw_networkx_edges
    draw_networkx_labels
    """
    import matplotlib.pyplot as plt
    import numpy as np

    if ax is None:
        ax = plt.gca()
    if edge_labels is None:
        labels = {(u, v): d for u, v, d in G.edges(data=True)}
    else:
        labels = edge_labels
    text_items = {}
    for (n1, n2), label in labels.items():
        (x1, y1) = pos[n1]
        (x2, y2) = pos[n2]
        (x, y) = (
            x1 * label_pos + x2 * (1.0 - label_pos),
            y1 * label_pos + y2 * (1.0 - label_pos),
        )
        pos_1 = ax.transData.transform(np.array(pos[n1]))
        pos_2 = ax.transData.transform(np.array(pos[n2]))
        linear_mid = 0.5*pos_1 + 0.5*pos_2
        d_pos = pos_2 - pos_1
        rotation_matrix = np.array([(0,1), (-1,0)])
        ctrl_1 = linear_mid + rad*rotation_matrix@d_pos
        ctrl_mid_1 = 0.5*pos_1 + 0.5*ctrl_1
        ctrl_mid_2 = 0.5*pos_2 + 0.5*ctrl_1
        bezier_mid = 0.5*ctrl_mid_1 + 0.5*ctrl_mid_2
        (x, y) = ax.transData.inverted().transform(bezier_mid)

        if rotate:
            # in degrees
            angle = np.arctan2(y2 - y1, x2 - x1) / (2.0 * np.pi) * 360
            # make label orientation "right-side-up"
            if angle > 90:
                angle -= 180
            if angle < -90:
                angle += 180
            # transform data coordinate angle to screen coordinate angle
            xy = np.array((x, y))
            trans_angle = ax.transData.transform_angles(
                np.array((angle,)), xy.reshape((1, 2))
            )[0]
        else:
            trans_angle = 0.0
        # use default box of white with white border
        if bbox is None:
            bbox = dict(boxstyle="round", ec=(1.0, 1.0, 1.0), fc=(1.0, 1.0, 1.0))
        if not isinstance(label, str):
            label = str(label)  # this makes "1" and 1 labeled the same

        t = ax.text(
            x,
            y,
            label,
            size=font_size,
            color=font_color,
            family=font_family,
            weight=font_weight,
            alpha=alpha,
            horizontalalignment=horizontalalignment,
            verticalalignment=verticalalignment,
            rotation=trans_angle,
            transform=ax.transData,
            bbox=bbox,
            zorder=1,
            clip_on=clip_on,
        )
        text_items[(n1, n2)] = t

    ax.tick_params(
        axis="both",
        which="both",
        bottom=False,
        left=False,
        labelbottom=False,
        labelleft=False,
    )

    return text_items

def visualize_graph(graph):
    pos = nx.spring_layout(graph)
    plt.figure(figsize=(8, 8))
    fig, ax = plt.subplots()
    nx.draw_networkx_nodes(graph, pos, node_size=500, node_color='skyblue')
    nx.draw_networkx_labels(graph, pos, ax=ax, font_size=8)
    curved_edges = [edge for edge in graph.edges()]
    arc_rad = 0.25
    nx.draw_networkx_edges(graph, pos, edgelist=curved_edges, connectionstyle=f'arc3, rad = {arc_rad}', arrows=True)
    edge_weights = nx.get_edge_attributes(graph, 'weight')
    curved_edge_labels = {edge[:2]: edge_weights[edge] for edge in edge_weights}
    my_draw_networkx_edge_labels(graph, pos, ax=ax, edge_labels=curved_edge_labels,rotate=False,rad = arc_rad)
    plt.show()

def optimiseTransformations(associations):
  graphList = []
  # Start with a single frame
  for keyFrame in associations:
    frame = associations[keyFrame]['data']
    transformations = {}
    print(f"frame: {keyFrame}")
    # Calculate the rigid transformations between all the cameras
    for c1 in frame:
      for c2 in frame:
        if c1 != c2:
          # Get points from c1 and c2
          points1 = numpy.mat(frame[c1])
          points2 = numpy.mat(frame[c2])
          ret_R, ret_t = rigid_transform_3D(points1, points2)
          T = numpy.eye(4)
          T[:3, :3] = ret_R
          T[:3, 3] = ret_t.squeeze()

          Tinv = numpy.linalg.inv(T)
          # Calculate the error
          errorC1C2 = calculate_transformation_error(ret_R, ret_t, points1, points2)
          errorC2C1 = calculate_transformation_error(Tinv[:3, :3], Tinv[:3, 3].reshape(3, 1), points2, points1)
          if c1 not in transformations:
            transformations[c1] = {}
          if c2 not in transformations:
            transformations[c2] = {}

          transformations[c1][c2] = {'transformation': T, 'error': errorC1C2}
          transformations[c2][c1] = {'transformation': Tinv, 'error': errorC2C1}
          print(f"Error: {c1}->{c2}: {errorC1C2}, {c2}->{c1}: {errorC2C1}")

    # Now construct a graph
    G = nx.MultiDiGraph()
    for camera in list(transformations.keys()):
      G.add_node(camera)
    for c1 in transformations:
      for c2 in transformations[c1]:
        transform = transformations[c1][c2]
        if not G.has_edge(c1, c2):
          G.add_edge(c1, c2, weight=transform['error'], transformation=transform['transformation'])
    graphList.append(G)
  
  # Now find the minimum spanning tree
  optimal_graph = minimum_spanning_tree(graphList)
  return optimal_graph

# write the main function
if __name__ == "__main__":
    def generate_points():
        return numpy.random.rand(5, 3)

    # Create the associations object
    associations = {
        0: {
            'camera_1': generate_points(),
            'camera_2': generate_points(),
            'camera_3': generate_points(),
            'camera_4': generate_points()
        },
        1: {
            'camera_1': generate_points(),
            'camera_2': generate_points(),
            'camera_3': generate_points(),
            'camera_4': generate_points()
        },
        2: {
            'camera_1': generate_points(),
            'camera_2': generate_points(),
            'camera_3': generate_points(),
            'camera_4': generate_points()
        }
    }

    # Test the function returns a networkx MultiDiGraph object
    result = optimiseTransformations(associations)
    print(find_all_paths(result))
    # assert isinstance(result, nx.MultiDiGraph)

    # Test the number of nodes in the graph
    assert result.number_of_nodes() == 4

    # Test the number of edges in the graph
    # Check that the number of edges in the minimum spanning tree is within the expected range
    num_nodes = len(result.nodes)
    expected_min_edges = num_nodes - 1
    expected_max_edges = (num_nodes * (num_nodes - 1)) // 2  # Complete graph
    num_edges = len(result.edges)
    assert num_edges >= expected_min_edges, f"Too few edges: {num_edges} < {expected_min_edges}"
    assert num_edges <= expected_max_edges, f"Too many edges: {num_edges} > {expected_max_edges}"

    # Test the edge weights and transformations
    # for edge in result.edges(data=True):
    #     c1, c2, data = edge
    #     assert "transformation" in data
    #     assert "weight" in data

    # More exhaustive tests needed here
    print("All tests passed")

    # pos = nx.spring_layout(result)
    pos=nx.circular_layout(result, scale=5)
    nx.draw(result, pos, with_labels=True, connectionstyle='arc3, rad = 0.3')
    edge_labels=dict([((u,v,), round(d['weight'], 2))
              for u,v,d in result.edges(data=True)])
    nx.draw_networkx_edge_labels(result, pos, edge_labels=edge_labels, label_pos=0.4, font_size=7)             
    plt.draw()
    plt.show()
