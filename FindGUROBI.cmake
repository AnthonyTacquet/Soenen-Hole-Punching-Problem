
# Find Gurobi installation

find_path(GUROBI_INCLUDE_DIRS
        NAMES gurobi_c++.h gurobi_c.h
        HINTS ${GUROBI_HOME} $ENV{GUROBI_HOME}
        ${GUROBI_DIR}
        $ENV{GUROBI_HOME}
        PATH_SUFFIXES include
)

# Find Gurobi C library
find_library(GUROBI_LIBRARY
        NAMES gurobi140 gurobi130 gurobi120 gurobi
        HINTS ${GUROBI_HOME} $ENV{GUROBI_HOME}
        PATH_SUFFIXES lib)

# Find Gurobi C++ library
find_library(GUROBI_CXX_LIBRARY
        NAMES
        gurobi_c++
        gurobi_c++md2017
        gurobi_c++mt2017
        HINTS ${GUROBI_HOME} $ENV{GUROBI_HOME}
        ${GUROBI_DIR}
        $ENV{GUROBI_HOME}
        PATH_SUFFIXES lib
)

include(FindPackageHandleStandardArgs)

find_package_handle_standard_args(GUROBI
        REQUIRED_VARS
        GUROBI_INCLUDE_DIRS
        GUROBI_LIBRARY
        GUROBI_CXX_LIBRARY
)

mark_as_advanced(
        GUROBI_INCLUDE_DIRS
        GUROBI_LIBRARY
        GUROBI_CXX_LIBRARY
)
