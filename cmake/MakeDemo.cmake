# Assembles the browser demonstration (bindings/wasm/demo): the page template, the simulator as
# one script with the WebAssembly inside (flukt-single.js), and the example files it offers, as
# raw text blocks. Writes a complete page that opens from the disk, with Flukt's icon (ICON, an
# SVG file) inside it, and the page's content alone for hosts that add the document around it.
#
#   cmake -DTEMPLATE=... -DMODULE=... -DEXAMPLES=<folder> -DFILES=<a|b|...> [-DICON=<file.svg>]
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

# The icon as a data: URL, so that the page stays one file; the characters that a URL or the
# attribute cannot hold are percent-encoded, "%" first.
set(icon_link "")
if(ICON AND EXISTS "${ICON}")
    file(READ "${ICON}" icon)
    string(STRIP "${icon}" icon)
    string(REPLACE "%" "%25" icon "${icon}")
    string(REPLACE "#" "%23" icon "${icon}")
    string(REPLACE "\"" "%22" icon "${icon}")
    string(REPLACE "<" "%3C" icon "${icon}")
    string(REPLACE ">" "%3E" icon "${icon}")
    string(REPLACE " " "%20" icon "${icon}")
    string(REPLACE "\r" "" icon "${icon}")
    string(REPLACE "\n" "" icon "${icon}")
    set(icon_link "<link rel=\"icon\" href=\"data:image/svg+xml,${icon}\">\n")
endif()

file(WRITE "${PAGE}" "<!doctype html>
<html lang=\"en\">
<head>
<meta charset=\"utf-8\">
<meta name=\"viewport\" content=\"width=device-width, initial-scale=1, viewport-fit=cover\">
${icon_link}</head>
<body>
${page}
</body>
</html>
")
