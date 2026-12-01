#ifndef _FAL_CFG_H_
#define _FAL_CFG_H_

#define FAL_PART_HAS_TABLE_CFG

/* ===================== Flash device Configuration ========================= */
extern const struct fal_flash_dev stm32h7_onchip_flash;
extern const struct fal_flash_dev w25q64_flash;

/* flash device table */
#define FAL_FLASH_DEV_TABLE          \
{                                    \
    &stm32h7_onchip_flash,           \
    &w25q64_flash,                   \
}

/* ====================== Partition Configuration ========================== */
#define FAL_PART_TABLE                                                               \
{                                                                                    \
    {FAL_PART_MAGIC_WORD,       "bl",   "stm32_onchip",          0,  128 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD,      "app",   "stm32_onchip",  128 * 1024,  896 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD,   "fdb_kv",         "w25q64",          0,  512 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD,   "fdb_ts",         "w25q64",  512 * 1024, 1024 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD, "download",         "w25q64", 1536 * 1024, 1024 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD,  "factory",         "w25q64", 2560 * 1024, 1024 * 1024, 0}, \
    {FAL_PART_MAGIC_WORD,   "assets",         "w25q64", 3584 * 1024, 4608 * 1024, 0}, \
}

#endif /* _FAL_CFG_H_ */
