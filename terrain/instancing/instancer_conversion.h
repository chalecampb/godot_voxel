#ifndef VOXEL_INSTANCER_CONVERSION_H
#define VOXEL_INSTANCER_CONVERSION_H

#include "../../util/godot/classes/mesh.h"
#include "../../util/godot/classes/multimesh.h"

namespace zylann::voxel {

// Returns the MultiMesh to give to the node created for one block when converting an instancer to nodes.
// If `duplicate` is true, returns a copy of `src` using `mesh` (`src` is not modified). Otherwise returns `src` itself.
Ref<MultiMesh> get_multimesh_for_node_conversion(const Ref<MultiMesh> &src, const Ref<Mesh> &mesh, bool duplicate);

} // namespace zylann::voxel

#endif // VOXEL_INSTANCER_CONVERSION_H
