# Writes OUTPUT, C++ with the texts of HEADERS (relative to SOURCE_DIR), which
# translated firmware is compiled with, and a digest of them and of the
# translator's SOURCES.
set(text "#include \"costar/target/translate/compiler.hpp\"\n\nnamespace costar::target::translate {\n\n")
set(entries "")
set(all "")
set(number 0)
foreach(header IN LISTS HEADERS)
  file(READ "${SOURCE_DIR}/${header}" content)
  string(APPEND all "${header}\n${content}")
  string(APPEND text "static constexpr char kHeader${number}[] = R\"COSTAR(${content})COSTAR\";\n")
  string(APPEND entries "    {\"${header}\", kHeader${number}},\n")
  math(EXPR number "${number} + 1")
endforeach()
foreach(source IN LISTS SOURCES)
  file(READ "${SOURCE_DIR}/${source}" content)
  string(APPEND all "${source}\n${content}")
endforeach()
string(SHA256 digest "${all}")
string(APPEND text "\nstatic constexpr Header kHeaders[] = {\n${entries}};\n\n"
  "std::span<const Header> embedded_headers() { return kHeaders; }\n"
  "std::string_view translator_digest() { return \"${digest}\"; }\n\n}  // namespace costar::target::translate\n")
file(WRITE "${OUTPUT}" "${text}")
