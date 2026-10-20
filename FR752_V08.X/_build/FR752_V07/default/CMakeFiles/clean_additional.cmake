# Additional clean files
cmake_minimum_required(VERSION 3.16)

if("${CONFIG}" STREQUAL "" OR "${CONFIG}" STREQUAL "")
  file(REMOVE_RECURSE
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.cmf"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.hex"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.hxl"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.mum"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.o"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.sdb"
  "D:\\yiming\\00work\\FR752_V08.X\\out\\FR752_V07\\default.sym"
  )
endif()
