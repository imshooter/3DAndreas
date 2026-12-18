#pragma once

#include <cstddef>

#include <amx/amx.h>

/**
 * The functions of the abstract machine that a server hands its plugins, in the order of the
 * `PLUGIN_AMX_EXPORT` table of SA-MP, which open.mp keeps for its legacy plugins. Each server gives
 * its table to `setFunctions` before any script loads.
 */
namespace physics::amxapi {

void setFunctions(void* const* table);
int findNative(AMX* amx, const char* name, int* index);
int getAddr(AMX* amx, cell address, cell** physical);
int setString(cell* destination, const char* source, bool pack, size_t size);
int registerNatives(AMX* amx, const AMX_NATIVE_INFO* natives, int count);
int findPublic(AMX* amx, const char* name, int* index);
int push(AMX* amx, cell value);
int exec(AMX* amx, cell* result, int index);

}
