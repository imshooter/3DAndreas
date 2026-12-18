#include "host.hpp"

#include <cstdarg>
#include <cstdio>

namespace physics::host {

void print(const char* format, ...) {
	char text[1024];
	va_list arguments;
	va_start(arguments, format);
	std::vsnprintf(text, sizeof text, format, arguments);
	va_end(arguments);
	printLine(text);
}

void warn(const char* format, ...) {
	char text[1024];
	va_list arguments;
	va_start(arguments, format);
	std::vsnprintf(text, sizeof text, format, arguments);
	va_end(arguments);
	warnLine(text);
}

}
