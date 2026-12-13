import { it, expect } from "vitest";
import { paramChange, group, visible } from "./lib";
it("couples noise parameters", () => {
  expect(paramChange({}, "R", 0.25).sigma).toBe(0.5);
  expect(paramChange({}, "sigma", 2).R).toBe(4);
});
it("discovers prefixes", () => {
  expect(group("S1.G.SG1.ain")).toBe("S1.G");
  expect(
    visible([{ id: "z", kind: "Maximum" } as any], "Max", {}),
  ).toHaveLength(1);
});
