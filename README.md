# NDQuadtree

C++ implementation of an N-dimensional quadtree with additional features.

## Description

The goal of this project was to create a general-purpose space-partitioning data structure capable of performing a variety of tasks usually handled by multiple different data structures. Each of its core features will be described separately.

### Construction in any dimension

Most commonly used versions of this space-partitioning technique are [quadtrees](https://en.wikipedia.org/wiki/Quadtree) (2D) and [octrees](https://en.wikipedia.org/wiki/Octree) (3D), but in principle, it can be used in any number of dimensions, with the internal structures remaining very similar. The key observation is that almost all internal operations can be handled dimension by dimension, which is exploited in this project. The implementation uses C++ templates to instantiate a tree in any dimension based on a template parameter. This way, there is no need to have separate implementations for different dimensions.

### Point and N-dimensional elements

A standard quadtree stores only point elements, but that is not always sufficient. For example, a reasonable requirement in 2D is to populate a space with rectangles (axis-aligned 2D objects) and then query which of them intersect a rectangular query window. This may seem like an easy extension, but it raises the question of what to do with rectangles that cross the boundaries of quadtree nodes. In this implementation, point elements and N-dimensional elements can be stored in the tree simultaneously. The solution is as follows: First, the midpoint of an N-dimensional element is calculated. The element is then treated as a point element. Secondly, each node stores not only its boundaries, but also its extended boundaries. When an element extends beyond a node's boundaries, its extended boundaries are adjusted to fully encompass the stored element. This means that nodes can overlap, but that is not a problem. The updated extended boundary values are then propagated upwards to the root node. When a query is performed, the extended boundaries are used instead of the normal boundaries, so no elements are missed even if their boundaries stick out of the base boundaries of the node.

### Multiple elements at the same position

A reasonable requirement is for multiple objects to be stored at the same coordinates in space. Thus, the quadtree should be able to handle this situation as well. Every insertion, deletion, or relocation operation can optionally take an ID along with the object's coordinates. This way, the correct element can always be found.

### Relocation

In some situations, a space-partitioning data structure is needed for objects that move through space. Quadtrees are well suited for this because the way they partition space is predetermined and does not depend on the elements themselves. As a result, their internal structure cannot become degenerate. Element relocation can always be implemented naively by deleting and reinserting the element. The time complexity of this approach is O(log(n)), since both insertion and deletion in a quadtree have O(log(n)) complexity. However, there is room for improvement, based on the observation that an element will most likely move to a position close to its current one. In the best-case scenario, the leaf node containing the current coordinates is the same as the one containing the new coordinates. In that case, no changes need to be done to the tree structure and the coordinates just have to be updated. Even if this is not the case, the new coordinates will probably belong to another node with the same parent or grandparent. In this situation, the move can still be performed more efficiently than a full removal and reinsertion of the element, because the tree structure does not have to be modified all the way up to the root node.

### Location queries

This is the standard functionality that quadtrees were designed for. This implementation provides two types of location queries. The first is a point query. All elements whose boundaries contain the given point are returned. The second is an N-dimensional range query. All elements whose boundaries intersect a given N-dimensional axis-aligned query window are returned (e.g. a rectangle in 2D or a rectangular cuboid in 3D).

### N-closest elements queries

Sometimes, instead of finding elements within a given region, it is useful to find the N closest elements to a given point. This is what [k-d trees](https://en.wikipedia.org/wiki/K-d_tree) are designed for, but it may be undesirable to construct a k-d tree in addition to a quadtree just for this purpose. This implementation provides similar functionality using an iterative approach. With a given step, an N-dimensional range query with that size is constructed around the specified point. If the first query returns enough elements, they are sorted by distance and returned. Nodes and elements that have already been visited are marked as checked, so they are not processed again in subsequent iterations. This process continues until the required number of closest elements has been found.

### Ray query

The quadtree structure can also be used to find elements intersected by a ray. Other techniques, such as [bounding volume hierarchies](https://en.wikipedia.org/wiki/Bounding_volume_hierarchy), are commonly used for this purpose and come with their own benefits and challenges. Although this is not the most efficient way to perform a ray query, the performance can be quite acceptable when the number of intersecting elements is small. The implementation begins by testing the intersection of a given ray with the boundaries of the quadtree's root node. If they intersect, the test is performed recursively on the node's child nodes. Otherwise, the node is discarded. This process continues until a leaf node is reached. Then, the elements themselves are tested for the intersection with the ray. This query is implemented only for the 2D and 3D cases because generalizing the ray intersection algorithm is not trivial.

### Memory reuse

As elements are inserted, deleted, and relocated, the tree structure changes as well, resulting in a large number of heap allocations and deallocations. To address this issue, a helper class called PointerManager was implemented. Instead of deallocating memory that is no longer needed, the pointer is stored in this class for later reuse. Whenever a new allocation is required, the pointer is reused, and a new object is constructed at that memory location using placement new.

### Showcase

#### Quadtree Video
[![Quadtree](Quadtree.png)](https://www.youtube.com/watch?v=Lq2NmKvXdqA)

#### Octree Video
[![Octree](Octree.png)](https://www.youtube.com/watch?v=oLElp-Geyj0)

## Dependencies, installation and execution

The NDQuadTree implementation uses only the standard library, so no external dependencies are required. It can be used by including the QuadTree.h header.

The implementation was compiled and tested on:
* x64 MSVC 19.41.34120 (C++20, /W4) 
* x86-64 clang 19.1.0 (-std=c++20 -Weverything -Wno-c++98-compat-pedantic -Wno-padded -Wno-float-equal)
* x86-64 gcc 14.2 (-std=c++20 -Wextra -Wall -Wno-padded -Wno-float-equal)

Floating-point equality is tested in this project, but not when comparing the results of calculations, so disabling -Wfloat-equal warnings is justified here.

## Author

Ing. Tomáš Jarůšek \[[LinkedIn](https://www.linkedin.com/in/tomáš-jarůšek-7a765284)\]

## License

This project is licensed under the GNU GPLv3 License - see the LICENSE.md file for details.