#define FILTERSCRIPT

#include <a_samp>
#include <3DAndreas>

/**
 * A filterscript with a ball of its own, for tests/reload.pwn.
 */

public OnFilterScriptInit() {
    new const Physic:ball = A3D_CreateSphere(2114, 0.12, 1700.0, -2540.0, 20.0, 0.6);
    SetSVarInt("a3dfs_object", A3D_GetObjectID(ball));
    return 1;
}
