#pragma once


// See https://github.com/KjellKod/g3log/blob/master/docs/API_custom_formatting.md
// for adding custom log levels

// Used for logging in CSV format to files for debugging.
const LEVELS CSV{INFO.value + 1, {"CSV"}};

// Used for logging protobufs to replay files, can be visualized in Thunderscope.
const LEVELS VISUALIZE{INFO.value + 2, {"VISUALIZE"}};

// Used for sending data to the PlotJuggler program for debugging.
// https://github.com/plotjuggler/plotjuggler
const LEVELS PLOTJUGGLER{INFO.value + 3, {"PLOTJUGGLER"}};
