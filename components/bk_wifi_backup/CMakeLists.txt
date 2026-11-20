set(incs include)
set(srcs)

if (CONFIG_BK_WIFI_BACKUP)
	list(APPEND srcs src/bk_wifi_backup.c)
	if (CONFIG_BK_WIFI_BACKUP_CLI)
		list(APPEND srcs src/bk_wifi_backup_cli.c)
	endif()
endif()

# Keep psa_mbedtls unconditional: this CMake file is also evaluated during the
# requirements-scan pass, before CONFIG_PSA_MBEDTLS exists. The Kconfig below
# gates the component on PSA_MBEDTLS, so the dependency is harmless when off.
set(req bk_common bk_wifi_driver easy_flash psa_mbedtls bk_uid)
if (CONFIG_BK_WIFI_BACKUP_CLI)
	list(APPEND req bk_cli)
endif()

armino_component_register(SRCS "${srcs}" INCLUDE_DIRS "${incs}" PRIV_REQUIRES "${req}")
