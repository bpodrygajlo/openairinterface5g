# SPDX-License-Identifier: LicenseRef-CSSL-1.0

add_executable(test_nrLDPC_offload test_nrLDPC_offload.c ../nrLDPC_offload.c)
target_include_directories(test_nrLDPC_offload PRIVATE ..)
target_link_libraries(test_nrLDPC_offload PRIVATE thread-pool utils pthread LOG minimal_lib)
add_dependencies(tests test_nrLDPC_offload)
add_test(NAME test_nrLDPC_offload COMMAND ./test_nrLDPC_offload)
