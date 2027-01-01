package frc;

import static org.junit.platform.engine.discovery.DiscoverySelectors.selectMethod;
import static org.junit.platform.engine.discovery.DiscoverySelectors.selectPackage;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import org.junit.platform.engine.TestExecutionResult;
import org.junit.platform.engine.support.descriptor.MethodSource;
import org.junit.platform.launcher.TagFilter;
import org.junit.platform.launcher.TestExecutionListener;
import org.junit.platform.launcher.TestIdentifier;
import org.junit.platform.launcher.core.LauncherDiscoveryRequestBuilder;
import org.junit.platform.launcher.core.LauncherFactory;

/**
 * The program that {@link TestTheTests} starts to run tests on broken code. Don't run it yourself.
 * It writes a line for every test: name, PASSED / CAUGHT (a check failed) / CRASHED (any other exception), and the message.
 */
final class RunTests {
    private RunTests() {}

    /** @param args the file to write to, and the test to run as class#method (without it, every test runs) */
    public static void main(String[] args) throws Exception {
        List<String> lines = new ArrayList<>();
        var request = LauncherDiscoveryRequestBuilder.request()
                .selectors(args.length > 1 ? selectMethod(args[1]) : selectPackage("frc"))
                .filters(TagFilter.excludeTags(TestTheTests.TAG))
                .build();

        LauncherFactory.create().execute(request, new TestExecutionListener() {
            @Override
            public void executionFinished(TestIdentifier test, TestExecutionResult result) {
                Throwable error = result.getThrowable().orElse(null);
                if (!test.isTest() && error == null) return;

                String name = test.getSource().filter(MethodSource.class::isInstance).map(MethodSource.class::cast)
                        .map(method -> method.getClassName() + "#" + method.getMethodName()).orElse(test.getDisplayName());
                String status = error == null ? "PASSED" : error instanceof AssertionError ? "CAUGHT" : "CRASHED";
                lines.add(name + "\t" + status + "\t" + String.valueOf(error).replaceAll("\\s+", " "));
            }
        });

        Files.write(Path.of(args[0]), lines);
        System.exit(0); // the simulation leaves threads running
    }
}
