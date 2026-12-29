file(READ search.ptx data)
file(WRITE search_ptx.hpp "constexpr char search_ptx[] = R\"ptx(${data})ptx\";\n")
