#pragma once
// Copia questo file in include/secrets.h (ignorato da git) e metti i valori veri.
#define WIFI_SSID "nome-rete"
#define WIFI_PASSWORD "password"

// Facoltativo: se non e' vuoto, serve per ogni comando tranne status, diag e hold. La pagina lo chiede una volta,
// tools/braccio.py lo legge da BRACCIO_TOKEN. Viaggia in chiaro sulla rete di casa. Al massimo 64 caratteri ASCII.
#define API_TOKEN ""
