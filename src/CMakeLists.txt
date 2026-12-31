project(aruco)

add_definitions(-DARUCO_BUILD)

if(WIN32)
    add_definitions(-D_USE_MATH_DEFINES -DNOMINMAX)
endif()

file(GLOB srcs "*.c" "*.cpp" "*.h" "*.hpp")

add_library(aruco STATIC ${srcs})

target_include_directories(aruco SYSTEM PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(aruco SYSTEM PUBLIC "${OpenCV_INCLUDE_DIRS}")


target_link_libraries(${PROJECT_NAME} PUBLIC opencv_core opencv_imgproc)

if(TARGET opencv_calib3d)
    target_link_libraries(${PROJECT_NAME} PUBLIC opencv_calib3d)
else()
    target_link_libraries(${PROJECT_NAME} PUBLIC opencv_calib)
endif()

set(perms PERMISSIONS OWNER_READ OWNER_WRITE GROUP_READ WORLD_READ)
set(perms2 ${perms} OWNER_EXECUTE GROUP_EXECUTE WORLD_EXECUTE)

file(GLOB hdrs "${CMAKE_CURRENT_SOURCE_DIR}/*.h" LIST_DIRECTORIES FALSE)
# unlike file(COPY), configure_file() copies a header again when it changes
foreach(hdr IN LISTS hdrs)
    get_filename_component(name "${hdr}" NAME)
    configure_file("${hdr}" "${CMAKE_CURRENT_BINARY_DIR}/include/aruco/${name}" COPYONLY)
endforeach()
