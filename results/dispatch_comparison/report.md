success rate and mean time to success (s) by condition

| condition      | protocol          |   success |   time_to_success |   kB_after_query |   n |
|:---------------|:------------------|----------:|------------------:|-----------------:|----:|
| default        | global            |     0.525 |             5.795 |          708.657 |  40 |
| default        | auction           |     0.5   |             7.16  |          729.79  |  40 |
| default        | hungarian         |     0.55  |             5.655 |         1026.4   |  40 |
| default        | search            |     0.95  |            15.282 |         1215.3   |  40 |
| default        | search_solo       |     0.625 |            14.296 |          736.26  |  40 |
| default        | search_nomaps     |     0.8   |            11.266 |          871.676 |  40 |
| default        | search_noclaims   |     0.8   |            12.344 |         1512.01  |  40 |
| default        | search_notakeover |     0.95  |            15.282 |         1208.76  |  40 |
| loss_30        | global            |     0.525 |             5.795 |          718.437 |  40 |
| loss_30        | auction           |     0.475 |             9.563 |          745.713 |  40 |
| loss_30        | hungarian         |     0.525 |             5.795 |         1036.08  |  40 |
| loss_30        | search            |     0.875 |            12.523 |         1228.93  |  40 |
| loss_30        | search_solo       |     0.675 |            15.741 |          732.733 |  40 |
| loss_30        | search_nomaps     |     0.85  |            11.618 |          894.772 |  40 |
| loss_30        | search_noclaims   |     0.8   |            11.163 |         1471.25  |  40 |
| loss_30        | search_notakeover |     0.875 |            12.523 |         1219     |  40 |
| range_4        | global            |     0.525 |             5.795 |          500.347 |  40 |
| range_4        | auction           |     0.425 |             8.876 |          526.729 |  40 |
| range_4        | hungarian         |     0.55  |             5.655 |         1026.4   |  40 |
| range_4        | search            |     0.925 |            17.443 |          856.781 |  40 |
| range_4        | search_solo       |     0.65  |            18.492 |          535.57  |  40 |
| range_4        | search_nomaps     |     0.85  |            14.682 |          605.355 |  40 |
| range_4        | search_noclaims   |     0.775 |            10.974 |         1091.5   |  40 |
| range_4        | search_notakeover |     0.925 |            17.443 |          838.985 |  40 |
| server_crash   | global            |     0.525 |             5.795 |          708.657 |  40 |
| server_crash   | auction           |     0.5   |             7.16  |          729.79  |  40 |
| server_crash   | hungarian         |     0     |           nan     |           67.865 |  40 |
| server_crash   | search            |     0.95  |            15.282 |         1215.3   |  40 |
| server_crash   | search_solo       |     0.625 |            14.296 |          736.26  |  40 |
| server_crash   | search_nomaps     |     0.8   |            11.266 |          871.676 |  40 |
| server_crash   | search_noclaims   |     0.8   |            12.344 |         1512.01  |  40 |
| server_crash   | search_notakeover |     0.95  |            15.282 |         1208.76  |  40 |
| frequent_moves | global            |     0.35  |             3.721 |          641.177 |  40 |
| frequent_moves | auction           |     0.3   |             5.875 |          649.646 |  40 |
| frequent_moves | hungarian         |     0.375 |             3.287 |          873.751 |  40 |
| frequent_moves | search            |     0.95  |            12.682 |          982.722 |  40 |
| frequent_moves | search_solo       |     0.55  |            20.373 |          671.422 |  40 |
| frequent_moves | search_nomaps     |     0.875 |            12.129 |          768.367 |  40 |
| frequent_moves | search_noclaims   |     0.85  |            15.95  |         1306.26  |  40 |
| frequent_moves | search_notakeover |     0.95  |            12.682 |          985.132 |  40 |
| chaser_crash   | global            |     0.125 |             0.72  |          500.85  |  40 |
| chaser_crash   | auction           |     0.1   |             0.9   |          484.527 |  40 |
| chaser_crash   | hungarian         |     0.125 |             0.72  |          872.211 |  40 |
| chaser_crash   | search            |     0.8   |            23.369 |         1083.84  |  40 |
| chaser_crash   | search_solo       |     0.55  |            21.845 |          557.833 |  40 |
| chaser_crash   | search_nomaps     |     0.675 |            18.1   |          641.933 |  40 |
| chaser_crash   | search_noclaims   |     0.725 |            18.793 |         1353.78  |  40 |
| chaser_crash   | search_notakeover |     0.25  |            23.64  |         1043.48  |  40 |

paired success difference, search minus each protocol (* = 95% CI excludes 0)

| condition      | vs                | search - other   |
|:---------------|:------------------|:-----------------|
| default        | auction           | +0.450 ± 0.156*  |
| default        | global            | +0.425 ± 0.170*  |
| default        | hungarian         | +0.400 ± 0.169*  |
| default        | search_noclaims   | +0.150 ± 0.112*  |
| default        | search_nomaps     | +0.150 ± 0.132*  |
| default        | search_notakeover | +0.000 ± 0.000   |
| default        | search_solo       | +0.325 ± 0.163*  |
| loss_30        | auction           | +0.400 ± 0.154*  |
| loss_30        | global            | +0.350 ± 0.165*  |
| loss_30        | hungarian         | +0.350 ± 0.165*  |
| loss_30        | search_noclaims   | +0.075 ± 0.108   |
| loss_30        | search_nomaps     | +0.025 ± 0.111   |
| loss_30        | search_notakeover | +0.000 ± 0.000   |
| loss_30        | search_solo       | +0.200 ± 0.175*  |
| range_4        | auction           | +0.500 ± 0.157*  |
| range_4        | global            | +0.400 ± 0.169*  |
| range_4        | hungarian         | +0.375 ± 0.167*  |
| range_4        | search_noclaims   | +0.150 ± 0.112*  |
| range_4        | search_nomaps     | +0.075 ± 0.083   |
| range_4        | search_notakeover | +0.000 ± 0.000   |
| range_4        | search_solo       | +0.275 ± 0.172*  |
| server_crash   | auction           | +0.450 ± 0.156*  |
| server_crash   | global            | +0.425 ± 0.170*  |
| server_crash   | hungarian         | +0.950 ± 0.068*  |
| server_crash   | search_noclaims   | +0.150 ± 0.112*  |
| server_crash   | search_nomaps     | +0.150 ± 0.132*  |
| server_crash   | search_notakeover | +0.000 ± 0.000   |
| server_crash   | search_solo       | +0.325 ± 0.163*  |
| frequent_moves | auction           | +0.650 ± 0.150*  |
| frequent_moves | global            | +0.600 ± 0.154*  |
| frequent_moves | hungarian         | +0.575 ± 0.155*  |
| frequent_moves | search_noclaims   | +0.100 ± 0.094*  |
| frequent_moves | search_nomaps     | +0.075 ± 0.108   |
| frequent_moves | search_notakeover | +0.000 ± 0.000   |
| frequent_moves | search_solo       | +0.400 ± 0.154*  |
| chaser_crash   | auction           | +0.700 ± 0.144*  |
| chaser_crash   | global            | +0.675 ± 0.147*  |
| chaser_crash   | hungarian         | +0.675 ± 0.147*  |
| chaser_crash   | search_noclaims   | +0.075 ± 0.108   |
| chaser_crash   | search_nomaps     | +0.125 ± 0.125   |
| chaser_crash   | search_notakeover | +0.550 ± 0.156*  |
| chaser_crash   | search_solo       | +0.250 ± 0.208*  |
