#ifndef INC_4PI_KVDB_SERVICE_H
#define INC_4PI_KVDB_SERVICE_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#include <flashdb.h>

fdb_err_t kvdb_service_init(void);
fdb_kvdb_t kvdb_service_get(void);
bool kvdb_service_is_ready(void);

#ifdef __cplusplus
}
#endif

#endif // INC_4PI_KVDB_SERVICE_H
