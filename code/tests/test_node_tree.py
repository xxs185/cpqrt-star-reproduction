"""Unit tests for Node and Tree."""
import numpy as np
from src.core.node import Node
from src.core.tree import Tree


def test_node_creation():
    n = Node(np.array([1.0, 2.0]))
    assert n.parent is None
    assert n.cost == 0.0
    assert n.children == []


def test_node_with_parent():
    parent = Node(np.array([0.0, 0.0]))
    child = Node(np.array([1.0, 0.0]), parent=parent, cost=1.0)
    assert child.parent is parent
    assert child in parent.children
    assert child.cost == 1.0


def test_tree_add():
    root = Node(np.array([0.0, 0.0]))
    t = Tree(root)
    n1 = t.add(np.array([1.0, 0.0]), parent=root, cost=1.0)
    assert len(t) == 2
    assert n1 in root.children


def test_tree_nearest():
    root = Node(np.array([0.0, 0.0]))
    t = Tree(root)
    a = t.add(np.array([1.0, 0.0]), parent=root)
    b = t.add(np.array([2.0, 0.0]), parent=a)
    nn = t.nearest(np.array([1.9, 0.0]))
    assert nn is b


def test_tree_near_radius():
    root = Node(np.array([0.0, 0.0]))
    t = Tree(root)
    t.add(np.array([1.0, 0.0]), parent=root)
    t.add(np.array([5.0, 0.0]), parent=root)
    t.add(np.array([10.0, 0.0]), parent=root)
    near = t.near(np.array([0.0, 0.0]), radius=3.0)
    positions = sorted(n.position[0] for n in near)
    assert positions == [0.0, 1.0]


def test_tree_rewire_updates_cost():
    root = Node(np.array([0.0, 0.0]))
    t = Tree(root)
    a = t.add(np.array([1.0, 0.0]), parent=root, cost=1.0)
    b = t.add(np.array([2.0, 0.0]), parent=a, cost=2.0)
    # Create a shortcut: b can be reached via root directly (cost 2.0) but also via a
    # Rewire b to root
    t.rewire(b, root)
    assert b.parent is root
    # cost should be distance from root to b = 2.0
    assert abs(b.cost - 2.0) < 1e-9
