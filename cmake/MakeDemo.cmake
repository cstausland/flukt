# Assembles the browser demonstration (bindings/wasm/demo): the page template, the simulator as
# one script with the WebAssembly inside (flukt-single.js), and the example files it offers, as
# raw text blocks. Writes a complete page that opens from the disk, and the page's content alone
# for hosts that add the document around it.
#
#   cmake -DTEMPLATE=... -DMODULE=... -DEXAMPLES=<folder> -DFILES=<a|b|...>
#         -DPAGE=<output.html> -DFRAGMENT=<output-content.html> -P MakeDemo.cmake

file(READ "${TEMPLATE}" template)
file(READ "${MODULE}" module)
string(FIND "${module}" "</script" found)
if(NOT found EQUAL -1)
    message(FATAL_ERROR "${MODULE} contains </script and cannot be put inside a page")
endif()

string(REPLACE "|" ";" FILES "${FILES}")
set(blocks "")
foreach(name IN LISTS FILES)
    file(READ "${EXAMPLES}/${name}" content)
    string(FIND "${content}" "</script" found)
    if(NOT found EQUAL -1)
        message(FATAL_ERROR "${name} contains </script and cannot be put inside a page")
    endif()
    string(APPEND blocks "<script type=\"text/plain\" data-path=\"${name}\">${content}</script>\n")
endforeach()

string(REPLACE "<!-- FLUKT_FILES -->" "${blocks}" page "${template}")
string(REPLACE "/* FLUKT_MODULE */" "${module}" page "${page}")
file(WRITE "${FRAGMENT}" "${page}")
file(WRITE "${PAGE}" "<!doctype html>
<html lang=\"en\">
<head>
<meta charset=\"utf-8\">
<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, viewport-fit=cover\">
</head>
<body>
${page}
</body>
</html>
")
