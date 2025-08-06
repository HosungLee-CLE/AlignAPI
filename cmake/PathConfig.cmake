# PREFIX PATH SETTING 
# set your local dependency path on below "PathConfig" module.
# cmake method find_package() will search dependency along CMAKE_PREFIX_PATH

set(CUSTOM_PREFIX_PATHS
    "C:/OpenCV/build/install"
    "C:/Git/copick3d_api/build"
    "C:/CoPick/common_lib_public"
    "C:/CoPick/aligner_public"
    "C:/boost_1_84_0"
    "C:/boost_1_84_0/stage/lib"
)

list(APPEND CMAKE_PREFIX_PATH ${CUSTOM_PREFIX_PATHS})