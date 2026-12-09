#include "USB.h"
#include "v5_api.h"
#include "vex_thread.h"
#include <cstdio>
#include <functional>
#include <streambuf>
#include <istream>

USBbuffer::USBbuffer(std::function<int()> f): next_(std::move(f)){}

USBbuffer::int_type USBbuffer::underflow(){
    int c;
    while((c = next_()) == -1){
        vex::this_thread::sleep_for(5);
    }
    char ch = static_cast<char>(c);
    setg(&ch, &ch, &ch + 1);
    return traits_type::to_int_type(ch);
}

USBStream::USBStream(std::function<int()> f):
    std::istream(nullptr), buf(std::move(f)) { rdbuf(&buf); }

USBStream uin([]() -> int { return vexSerialReadChar(1); });
