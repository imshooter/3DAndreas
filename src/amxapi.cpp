#include "amxapi.hpp"

namespace physics::amxapi {

namespace {

constexpr int Exec = 7;
constexpr int FindNative = 8;
constexpr int FindPublic = 9;
constexpr int GetAddr = 13;
constexpr int Push = 29;
constexpr int Register = 33;
constexpr int SetString = 37;

void* const* functions = nullptr;

template <typename Function>
Function function(int index) {
	return functions == nullptr ? nullptr : reinterpret_cast<Function>(functions[index]);
}

}

void setFunctions(void* const* table) {
	functions = table;
}

int findNative(AMX* amx, const char* name, int* index) {
	auto call = function<int (AMXAPI*)(AMX*, const char*, int*)>(FindNative);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, name, index);
}

int getAddr(AMX* amx, cell address, cell** physical) {
	auto call = function<int (AMXAPI*)(AMX*, cell, cell**)>(GetAddr);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, address, physical);
}

int setString(cell* destination, const char* source, bool pack, size_t size) {
	auto call = function<int (AMXAPI*)(cell*, const char*, int, int, size_t)>(SetString);
	return call == nullptr ? AMX_ERR_GENERAL : call(destination, source, pack ? 1 : 0, 0, size);
}

int registerNatives(AMX* amx, const AMX_NATIVE_INFO* natives, int count) {
	auto call = function<int (AMXAPI*)(AMX*, const AMX_NATIVE_INFO*, int)>(Register);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, natives, count);
}

int findPublic(AMX* amx, const char* name, int* index) {
	auto call = function<int (AMXAPI*)(AMX*, const char*, int*)>(FindPublic);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, name, index);
}

int push(AMX* amx, cell value) {
	auto call = function<int (AMXAPI*)(AMX*, cell)>(Push);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, value);
}

int exec(AMX* amx, cell* result, int index) {
	auto call = function<int (AMXAPI*)(AMX*, cell*, int)>(Exec);
	return call == nullptr ? AMX_ERR_GENERAL : call(amx, result, index);
}

}
