package frc;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import javax.tools.ToolProvider;
import org.junit.jupiter.api.DynamicTest;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.TestFactory;
import org.junit.jupiter.api.io.TempDir;

/**
 * Tests the tests: a test is only useful if it fails when the robot code is wrong.
 * This breaks one line of the robot code at a time, and checks that the right test notices.
 * The breaks are in {@link CodeBreaks}. Run it with: .\gradlew testTheTests
 *
 * <p>The real files are never changed. A broken copy is compiled into a temporary folder, and a new Java program runs
 * the test with the broken class in front of the good one.
 */
@Tag(TestTheTests.TAG)
class TestTheTests {
    static final String TAG = "testTheTests";

    private static final Path CODE = Path.of("src/main/java/frc");
    private static final int TIMEOUT_SECONDS = 180;

    /**
     * @param problem what goes wrong on the robot
     * @param file    the file to break, inside src/main/java/frc
     * @param find    the code to replace. It has to be in the file exactly once
     * @param replace the broken code
     * @param test    the test that has to notice, as class#method without "frc."
     */
    record Break(String problem, String file, String find, String replace, String test) {}

    private record Result(String test, String status, String message) {}

    @TempDir
    Path folder;

    /** without this, a test that always fails would look like a test that notices everything */
    @Test
    void everyTestPassesOnTheGoodCodeAndHasABreak() throws Exception {
        List<Result> results = run(null, null);

        assertEquals(List.of(), results.stream().filter(result -> !result.status.equals("PASSED")).toList());

        Set<String> tests = results.stream().map(Result::test).collect(Collectors.toCollection(TreeSet::new));
        Set<String> checked = CodeBreaks.ALL.stream().map(b -> "frc." + b.test).collect(Collectors.toCollection(TreeSet::new));
        assertEquals(String.join("\n", tests), String.join("\n", checked), "add a break to CodeBreaks for every test");
    }

    @TestFactory
    Stream<DynamicTest> everyBreakIsNoticed() {
        return CodeBreaks.ALL.stream().map(b -> DynamicTest.dynamicTest(
                b.test.substring(b.test.lastIndexOf('.') + 1) + " notices: " + b.problem, () -> checkThatItIsNoticed(b)));
    }

    private void checkThatItIsNoticed(Break b) throws Exception {
        Path classes = Files.createTempDirectory(folder, "broken");
        compileBroken(b, classes);

        List<Result> results = run(classes, "frc." + b.test);

        assertEquals(1, results.size(), "the test didn't run: " + results);
        Result result = results.get(0);
        // a crash doesn't count, because then it isn't the check of the test that found the problem
        assertEquals("CAUGHT", result.status, b.test + " didn't notice: " + b.problem + ". " + result.message);
        System.out.println("CAUGHT " + b.test + " | " + b.problem + " | " + result.message);
    }

    private static void compileBroken(Break b, Path classes) throws IOException {
        String code = Files.readString(CODE.resolve(b.file)).replace("\r\n", "\n");
        int first = code.indexOf(b.find);
        assertTrue(first >= 0 && code.indexOf(b.find, first + 1) < 0,
                "the code to break has to be in " + b.file + " exactly once, update it in CodeBreaks: " + b.find);

        Path source = classes.resolve(Path.of(b.file).getFileName());
        Files.writeString(source, code.replace(b.find, b.replace));

        var errors = new java.io.ByteArrayOutputStream();
        int exitCode = ToolProvider.getSystemJavaCompiler().run(null, null, errors, "-proc:none", "-nowarn",
                "-cp", System.getProperty("java.class.path"), "-d", classes.toString(), source.toString());
        assertEquals(0, exitCode, "the broken code has to compile: " + errors);
    }

    /** runs a test (or every test, if it is null) in a new Java program */
    private List<Result> run(Path brokenClasses, String test) throws Exception {
        String classPath = System.getProperty("java.class.path");
        if (brokenClasses != null) classPath = brokenClasses + System.getProperty("path.separator") + classPath;

        Path output = Files.createTempFile(folder, "output", ".txt");
        Path results = Files.createTempFile(folder, "results", ".txt");
        // the class path is too long for the command line of Windows, so the arguments are in a file
        List<String> arguments = new ArrayList<>(List.of(
                "--add-opens", "java.base/jdk.internal.vm=ALL-UNNAMED", "--add-opens", "java.base/java.lang=ALL-UNNAMED",
                "--enable-native-access=ALL-UNNAMED", "-Djunit.jupiter.extensions.autodetection.enabled=true",
                "-Djava.library.path=" + System.getProperty("java.library.path"),
                "-cp", classPath, RunTests.class.getName(), results.toString()));
        if (test != null) arguments.add(test);
        Path argumentFile = Files.createTempFile(folder, "arguments", ".txt");
        Files.write(argumentFile, arguments.stream().map(a -> '"' + a.replace("\\", "\\\\") + '"').toList());

        Process process = new ProcessBuilder(
                Path.of(System.getProperty("java.home"), "bin", "java").toString(), "@" + argumentFile)
                .redirectErrorStream(true).redirectOutput(output.toFile()).start();
        if (!process.waitFor(TIMEOUT_SECONDS, TimeUnit.SECONDS)) {
            process.destroyForcibly().waitFor();
            fail("the tests didn't finish in " + TIMEOUT_SECONDS + " seconds");
        }
        assertEquals(0, process.exitValue(), () -> "the test program crashed: " + readOutput(output));

        return Files.readAllLines(results).stream().map(line -> line.split("\t", 3))
                .map(part -> new Result(part[0], part[1], part[2])).toList();
    }

    private static String readOutput(Path output) {
        try {
            return new String(Files.readAllBytes(output));
        } catch (IOException e) {
            return e.toString();
        }
    }
}
