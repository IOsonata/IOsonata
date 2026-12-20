/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 * SPDX-FileCopyrightText: 2026 I-SYST inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * ESP32-C6 regulatory tables from ESP-IDF v5.5.1, commit
 * fcae32885b0296b32044cb99ecbdc50d98dddb83:
 * components/esp_wifi/regulatory/esp_wifi_regulatory.c and
 * components/esp_wifi/include/esp_wifi_types_generic.h.
 *
 * The C6 uses only the 2.4 GHz branch. Data and bitfield layout are unchanged.
 * SDK includes are replaced by the three private data types below. Two-byte
 * country strings use character initializers for C++; the two vendor data
 * symbols retain C linkage. See RISCV/Espressif/LICENSE-wifi-osi.txt.
 * run_wifi_regulatory.py checks every emitted byte against the pinned source.
 */

#include <stddef.h>
#include <stdint.h>

#define WIFI_MAX_SUPPORT_COUNTRY_NUM 176
#define WIFI_MAX_REGULATORY_RULE_NUM 2

typedef struct {
	uint8_t start_channel;
	uint8_t end_channel;
	uint16_t max_bandwidth : 3;
	uint16_t max_eirp : 6;
	uint16_t is_dfs : 1;
	uint16_t reserved : 6;
} wifi_reg_rule_t;

typedef struct {
	uint8_t n_reg_rules;
	wifi_reg_rule_t reg_rules[WIFI_MAX_REGULATORY_RULE_NUM];
} wifi_regulatory_t;

typedef struct {
	char cn[2];
	uint8_t regulatory_type;
} wifi_regdomain_t;

static_assert(sizeof(wifi_reg_rule_t) == 4, "C6 regulatory rule ABI");
static_assert(sizeof(wifi_regulatory_t) == 10, "C6 regulatory data ABI");
static_assert(offsetof(wifi_regulatory_t, reg_rules) == 2, "C6 regulatory data ABI");
static_assert(sizeof(wifi_regdomain_t) == 3, "C6 regulatory country ABI");

typedef enum {
	ESP_WIFI_REGULATORY_TYPE_DEFAULT,
	ESP_WIFI_REGULATORY_TYPE_CE,
	ESP_WIFI_REGULATORY_TYPE_ACMA,
	ESP_WIFI_REGULATORY_TYPE_ANATEL,
	ESP_WIFI_REGULATORY_TYPE_ISED,
	ESP_WIFI_REGULATORY_TYPE_SRRC,
	ESP_WIFI_REGULATORY_TYPE_OFCA,
	ESP_WIFI_REGULATORY_TYPE_WPC,
	ESP_WIFI_REGULATORY_TYPE_MIC,
	ESP_WIFI_REGULATORY_TYPE_KCC,
	ESP_WIFI_REGULATORY_TYPE_IFETEL,
	ESP_WIFI_REGULATORY_TYPE_RCM,
	ESP_WIFI_REGULATORY_TYPE_NCC,
	ESP_WIFI_REGULATORY_TYPE_FCC,
	ESP_WIFI_REGULATORY_TYPE_CU,
	ESP_WIFI_REGULATORY_TYPE_GT,
	ESP_WIFI_REGULATORY_TYPE_ID,
	ESP_WIFI_REGULATORY_TYPE_KE,
	ESP_WIFI_REGULATORY_TYPE_KP,
	ESP_WIFI_REGULATORY_TYPE_OM,
	ESP_WIFI_REGULATORY_TYPE_PK,
	ESP_WIFI_REGULATORY_TYPE_TG,
	ESP_WIFI_REGULATORY_TYPE_MAX,
} esp_wifi_regulatory_type_t;

extern "C" const wifi_regdomain_t regdomain_table[WIFI_MAX_SUPPORT_COUNTRY_NUM] = {
	{{'0', '1'}, ESP_WIFI_REGULATORY_TYPE_DEFAULT},
	{{'E', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'D'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'I'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'M'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'S'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'A', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'U'}, ESP_WIFI_REGULATORY_TYPE_ACMA},
	{{'A', 'W'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'A', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'A'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'B'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'D'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'G'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'M'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'B', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'O'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'R'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'B', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'Y'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'B', 'Z'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'C', 'A'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'C', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'I'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'O'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'R'}, ESP_WIFI_REGULATORY_TYPE_OFCA},
	{{'C', 'U'}, ESP_WIFI_REGULATORY_TYPE_CU},
	{{'C', 'X'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'Y'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'C', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'D', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'D', 'K'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'D', 'M'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'D', 'O'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'D', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'E', 'C'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'E', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'E', 'G'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'E', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'E', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'F', 'I'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'F', 'M'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'F', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'B'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'D'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'G', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'P'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'G', 'T'}, ESP_WIFI_REGULATORY_TYPE_GT},
	{{'G', 'U'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'G', 'Y'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'H', 'K'}, ESP_WIFI_REGULATORY_TYPE_OFCA},
	{{'H', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'H', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'H', 'T'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'H', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'I', 'D'}, ESP_WIFI_REGULATORY_TYPE_ID},
	{{'I', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'I', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'I', 'N'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'I', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'I', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'I', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'J', 'M'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'J', 'O'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'J', 'P'}, ESP_WIFI_REGULATORY_TYPE_MIC},
	{{'K', 'E'}, ESP_WIFI_REGULATORY_TYPE_KE},
	{{'K', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'K', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'K', 'P'}, ESP_WIFI_REGULATORY_TYPE_KP},
	{{'K', 'R'}, ESP_WIFI_REGULATORY_TYPE_KCC},
	{{'K', 'W'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'K', 'Y'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'K', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'B'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'C'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'I'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'K'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'L', 'V'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'A'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'C'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'D'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'H'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'M', 'K'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'O'}, ESP_WIFI_REGULATORY_TYPE_CU},
	{{'M', 'P'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'M', 'Q'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'V'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'W'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'X'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'M', 'Y'}, ESP_WIFI_REGULATORY_TYPE_GT},
	{{'N', 'A'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'N', 'G'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'N', 'I'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'N', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'N', 'O'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'N', 'P'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'N', 'Z'}, ESP_WIFI_REGULATORY_TYPE_OFCA},
	{{'O', 'M'}, ESP_WIFI_REGULATORY_TYPE_OM},
	{{'P', 'A'}, ESP_WIFI_REGULATORY_TYPE_OFCA},
	{{'P', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'G'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'K'}, ESP_WIFI_REGULATORY_TYPE_PK},
	{{'P', 'L'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'M'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'R'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'P', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'P', 'W'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'P', 'Y'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'Q', 'A'}, ESP_WIFI_REGULATORY_TYPE_OM},
	{{'R', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'R', 'O'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'R', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'R', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'R', 'W'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'A'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'G'}, ESP_WIFI_REGULATORY_TYPE_CU},
	{{'S', 'I'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'K'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'V'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'S', 'Y'}, ESP_WIFI_REGULATORY_TYPE_OM},
	{{'T', 'C'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'D'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'G'}, ESP_WIFI_REGULATORY_TYPE_TG},
	{{'T', 'H'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'R'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'T', 'W'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'T', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'U', 'A'}, ESP_WIFI_REGULATORY_TYPE_OM},
	{{'U', 'G'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'U', 'S'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'U', 'Y'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'U', 'Z'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'V', 'C'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'V', 'E'}, ESP_WIFI_REGULATORY_TYPE_ANATEL},
	{{'V', 'I'}, ESP_WIFI_REGULATORY_TYPE_ISED},
	{{'V', 'N'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'V', 'U'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'W', 'F'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'W', 'S'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'Y', 'E'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'Y', 'T'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'Z', 'A'}, ESP_WIFI_REGULATORY_TYPE_CE},
	{{'Z', 'W'}, ESP_WIFI_REGULATORY_TYPE_CE},
};

extern "C" const wifi_regulatory_t regulatory_data[] = {
	/* ESP_WIFI_REGULATORY_TYPE_DEFAULT */
	{
		1,  /* Number of rules */
		{
			{ 1, 11, 2, 20, 0, 0 },  /* chan:1~11, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_CE */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ACMA */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 36, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:36(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ANATEL */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 30, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:30(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ISED */
	{
		1,  /* Number of rules */
		{
			{ 1, 11, 2, 30, 0, 0 },  /* chan:1~11, max_bw:40M, max_power:30(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_CE */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_OFCA */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 36, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:36(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ANATEL */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 30, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:30(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_MIC */
	{
		2,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
			{ 14, 14, 1, 20, 0, 0 },  /* chan:14~14, max_bw:20M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_KCC */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 23, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:23(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_CE */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_OFCA */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 36, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:36(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ANATEL */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 30, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:30(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ISED */
	{
		1,  /* Number of rules */
		{
			{ 1, 11, 2, 30, 0, 0 },  /* chan:1~11, max_bw:40M, max_power:30(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_CU */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 23, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:23(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_GT */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 26, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:26(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_ID */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 26, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:26(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_KE */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 33, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:33(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_KP */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 1, 20, 0, 0 },  /* chan:1~13, max_bw:20M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_OM */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 0, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:0, reserved.*/
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_PK */
	{
		0,  /* Number of rules */
		{
		}
	},
	/* ESP_WIFI_REGULATORY_TYPE_TG */
	{
		1,  /* Number of rules */
		{
			{ 1, 13, 2, 20, 1, 0 },  /* chan:1~13, max_bw:40M, max_power:20(dBm), dfs:1, reserved.*/
		}
	},
};

// The independent station initially uses the common 1-11 / 20 MHz profile.
// Reject unknown domains and domains requiring DFS on these channels.
bool Esp32WifiCountry(const char *pCountry)
{
	const wifi_regulatory_t *domain;
	const wifi_reg_rule_t *rule;
	unsigned i;
	unsigned j;

	if (!pCountry || pCountry[2])
	{
		return false;
	}
	for (i = 0; i < WIFI_MAX_SUPPORT_COUNTRY_NUM; i++)
	{
		if (regdomain_table[i].cn[0] != pCountry[0] || regdomain_table[i].cn[1] != pCountry[1])
		{
			continue;
		}
		domain = &regulatory_data[regdomain_table[i].regulatory_type];
		for (j = 0; j < domain->n_reg_rules; j++)
		{
			rule = &domain->reg_rules[j];
			if (rule->start_channel <= 1 && rule->end_channel >= 11 && !rule->is_dfs && rule->max_eirp >= 20)
			{
				return true;
			}
		}
		return false;
	}
	return false;
}
