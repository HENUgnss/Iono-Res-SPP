package com.ionores.spp;

final class ChartResultModelResolver {
    private ChartResultModelResolver() {
    }

    static String resolve(String fallbackName, SppResult[] series) {
        if (series != null) {
            for (SppResult result : series) {
                if (result == null) continue;
                String name = RealtimeIonoModelCatalog.canonicalizeResultName(result.modelName);
                if (!name.isEmpty()) return name;
            }
        }
        return fallbackName;
    }
}
