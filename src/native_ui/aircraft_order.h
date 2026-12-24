/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef RK_AIRCRAFT_ORDER_H
#define RK_AIRCRAFT_ORDER_H

/*
 * Select Aircraft order with both O4 rows found: O4 Pro, O4 (Lite), Analog,
 * then the other stock rows in their stock order. Otherwise the stock order
 * with Analog appended.
 */
#define RK_AIRCRAFT_ROW_PRO    0
#define RK_AIRCRAFT_ROW_O4     1
#define RK_AIRCRAFT_ROW_ANALOG 2
#define RK_AIRCRAFT_ROW_REST   3

struct rk_aircraft_order {
    int count, o4, pro;
};

static inline int rk_aircraft_priority(const struct rk_aircraft_order *order)
{
    return order->o4 >= 0 && order->pro >= 0 && order->o4 < order->count &&
           order->pro < order->count && order->o4 != order->pro;
}

static inline int rk_aircraft_analog_row(const struct rk_aircraft_order *order)
{
    return order->count <= 0 ? -1
         : rk_aircraft_priority(order) ? RK_AIRCRAFT_ROW_ANALOG : order->count;
}

/* Return the stock index. Analog has no native index. */
static inline int rk_aircraft_stock_row(const struct rk_aircraft_order *order, int row)
{
    if (row < 0 || row >= order->count + 1 || row == rk_aircraft_analog_row(order)) return -1;
    if (!rk_aircraft_priority(order)) return row;
    if (row == RK_AIRCRAFT_ROW_PRO) return order->pro;
    if (row == RK_AIRCRAFT_ROW_O4) return order->o4;
    int index = row - RK_AIRCRAFT_ROW_REST;
    int first = order->o4 < order->pro ? order->o4 : order->pro;
    int second = order->o4 < order->pro ? order->pro : order->o4;
    if (index >= first) index++;
    if (index >= second) index++;
    return index;
}

static inline int rk_aircraft_view_row(const struct rk_aircraft_order *order, int index)
{
    if (!rk_aircraft_priority(order) || index < 0 || index >= order->count) return index;
    if (index == order->pro) return RK_AIRCRAFT_ROW_PRO;
    if (index == order->o4) return RK_AIRCRAFT_ROW_O4;
    return index + RK_AIRCRAFT_ROW_REST - (index > order->o4) - (index > order->pro);
}

#endif
